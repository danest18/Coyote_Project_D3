#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>

#include "pico/stdlib.h"

#include "configs/positions_config.h"

#include "drivers/motor.h"
#include "drivers/vl53l0x.h"

#include "control/position_control.h"

#include "communication/usb_serial.h"

// =================================================
// VARIABLES DE COMUNICACION
// =================================================

static char command_buffer[POSITION_COMMAND_BYTES];

static uint32_t command_index = 0;

static bool receiving_position = false;
static bool command_overflow = false;

// =================================================
// TRANSMISION NO BLOQUEANTE
// =================================================

static void send_text(const char *text)
{
    usb_serial_try_write(
        text,
        strlen(text)
    );
}

// =================================================
// ESTADO DEL CONTROLADOR
// =================================================

static const char *status_text(
    position_status_t status
)
{
    switch (status)
    {
        case POSITION_STOPPED:
            return "STOP";

        case POSITION_MOVING:
            return "MOVE";

        case POSITION_REACHED:
            return "OK";

        case POSITION_SENSOR_FAULT:
            return "SENSOR";

        case POSITION_LIMIT_FAULT:
            return "LIMIT";

        case POSITION_TIMEOUT:
            return "TIMEOUT";

        default:
            return "?";
    }
}

// =================================================
// TELEMETRIA
// =================================================

static void print_status(void)
{
    position_sample_t p =
        position_control_get_sample();

    motor_sample_t m =
        motor_get_sample();

    vl53l0x_sample_t h =
        vl53l0x_get_sample();

    char line[64];

    if (!h.valid ||
        time_us_64() - h.timestamp_us >
        POSITION_SENSOR_TIMEOUT_US)
    {
        send_text("VL53L0X: medicion invalida\r\n");
        return;
    }

    int n = snprintf(
        line,
        sizeof(line),

        "D:%.1f T:%.1f E:%.1f PWM:%d %s\r\n",

        (double)p.measured_cm,
        (double)p.target_cm,
        (double)p.error_cm,

        m.applied,

        status_text(p.status)
    );

    if (n > 0 && (size_t)n < sizeof(line))
    {
        usb_serial_try_write(
            line,
            (size_t)n
        );
    }
}

// =================================================
// MENU
// =================================================

static void print_menu(void)
{
    send_text(
        "p30: objetivo 30 cm\r\n"
        "e: iniciar | x: parar\r\n"
    );

    send_text(
        "+/-: limite PWM\r\n"
        "0: parar | s: estado | h: ayuda\r\n"
    );

    send_text(
        "f: objetivo minimo\r\n"
        "1-9: limite PWM | m: maximo\r\n"
    );
}

// =================================================
// PROCESAR DISTANCIA OBJETIVO
// =================================================

static void process_position(void)
{
    command_buffer[command_index] = '\0';

    char *end;

    float target = strtof(
        command_buffer,
        &end
    );

    if (command_overflow ||
        end == command_buffer ||
        *end != '\0' ||
        !isfinite(target))
    {
        send_text("Distancia invalida\r\n");
        return;
    }

    if (!position_control_set_target(target))
    {
        send_text("Objetivo fuera de 17-50 cm\r\n");
        return;
    }

    char line[48];

    snprintf(
        line,
        sizeof(line),
        "Objetivo: %.2f cm\r\n",
        (double)target
    );

    send_text(line);
}

// =================================================
// PROCESAR COMANDOS INDIVIDUALES
// =================================================

static void process_command(char c)
{
    position_sample_t p =
        position_control_get_sample();

    switch (c)
    {
        // Configurar nueva posicion

        case 'p':
        case 'P':

            receiving_position = true;

            command_index = 0;

            command_overflow = false;

            break;

        // Iniciar movimiento

        case 'e':
        case 'E':

            if (position_control_start())
                send_text("Control iniciado\r\n");
            else
                send_text("No se puede iniciar\r\n");

            break;

        // Apagado

        case 'x':
        case 'X':
        case '0':

            position_control_stop();

            send_text("Motor detenido\r\n");

            break;

        // Forward hacia el extremo minimo

        case 'f':
        case 'F':

            position_control_set_target(
                POSITION_MIN_CM
            );

            send_text("Objetivo: 17 cm\r\n");

            break;

        // Aumentar limite de velocidad

        case '+':

            position_control_set_duty_limit(
                p.duty_limit +
                POSITION_DUTY_STEP
            );

            break;

        // Disminuir limite de velocidad

        case '-':

            position_control_set_duty_limit(
                p.duty_limit -
                POSITION_DUTY_STEP
            );

            break;

        // Maxima velocidad permitida

        case 'm':
        case 'M':

            position_control_set_duty_limit(
                POSITION_MAX_DUTY
            );

            break;

        // Consultar estado

        case 's':
        case 'S':

            print_status();

            break;

        // Mostrar menu

        case 'h':
        case 'H':

            print_menu();

            break;

        default:

            if (c >= '1' && c <= '9')
            {
                position_control_set_duty_limit(
                    (c - '0') * 10
                );
            }

            break;
    }
}

// =================================================
// POLLING DE COMANDOS USB
// =================================================

static void commands_position_poll(void)
{
    char c;

    // Limitar trabajo por iteracion

    for (uint32_t i = 0; i < 8; i++)
    {
        if (!usb_serial_try_read(&c))
            return;

        // Parada prioritaria, incluso si se esta
        // escribiendo una distancia

        if (c == 'x' || c == 'X')
        {
            receiving_position = false;
            command_index = 0;
            command_overflow = false;

            position_control_stop();

            send_text("Motor detenido\r\n");

            continue;
        }

        if (receiving_position)
        {
            if (c == '\r' || c == '\n')
            {
                process_position();

                receiving_position = false;

                command_index = 0;

                command_overflow = false;
            }
            else if (command_index <
                     sizeof(command_buffer) - 1)
            {
                command_buffer[command_index++] = c;
            }
            else
            {
                command_overflow = true;
            }
        }
        else
        {
            process_command(c);
        }
    }
}

// =================================================
// POLLING DE TELEMETRIA
// =================================================

static void telemetry_position_poll(void)
{
    static uint64_t last_print = 0;

    uint64_t now = time_us_64();

    if (now - last_print <
        POSITION_TELEMETRY_US)
    {
        return;
    }

    last_print = now;

    print_status();
}

// =================================================
// PROGRAMA PRINCIPAL
// =================================================

int main(void)
{
    // Inicializar actuador apagado

    motor_init();

    // Inicializar sensor

    vl53l0x_init();

    // Inicializar controlador

    position_control_init();

    // Inicializar comunicacion

    usb_serial_init();

    while (true)
    {
        // Adquisicion del sensor

        vl53l0x_poll();

        // Comunicacion USB

        usb_serial_poll();

        // Seguridad por desconexion

        if (!usb_serial_is_connected())
        {
            position_control_stop();

            receiving_position = false;
            command_index = 0;
            command_overflow = false;

            motor_poll();

            continue;
        }

        // Recepcion de comandos

        commands_position_poll();

        // Control de posicion

        position_control_poll();

        // Actualizacion del actuador

        motor_poll();

        // Visualizacion

        telemetry_position_poll();
    }

    return 0;
}