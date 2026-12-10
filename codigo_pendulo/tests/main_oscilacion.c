#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "pico/stdlib.h"

#include "main_oscilacion.h"
#include "communication/usb_serial.h"
#include "control/position_control.h"
#include "drivers/motor.h"
#include "drivers/vl53l0x.h"

static bool oscillating = false;
static bool target_is_upper = true;
static char command_buffer[OSCILACION_COMMAND_BYTES];
static uint32_t command_index = 0;
static bool receiving_target = false;
static bool command_overflow = false;
static bool recovering_from_limit = false;

static void send_text(const char *text)
{
    usb_serial_try_write(text, strlen(text));
}

static const char *status_text(position_status_t status)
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

void main_oscilacion_print_menu(void)
{
    send_text(
        "e: iniciar oscilacion | x/0: apagar\r\n"
        "+/-: aumentar/disminuir limite PWM\r\n"
        "1-9: limite PWM | m: maximo PWM\r\n"
        "p<cm>: fijar objetivo | s: estado | h: ayuda\r\n"
    );
}

static void process_target(void)
{
    command_buffer[command_index] = '\0';

    char *end;
    float target = strtof(command_buffer, &end);

    if (command_overflow || end == command_buffer || *end != '\0' ||
        target < POSITION_MIN_CM || target > POSITION_MAX_CM)
    {
        send_text("Objetivo invalido\r\n");
        return;
    }

    if (position_control_set_target(target))
    {
        char line[48];
        snprintf(line, sizeof(line), "Objetivo fijo: %.2f cm\r\n", (double)target);
        send_text(line);
        target_is_upper = target >= POSITION_DEFAULT_CM;
        oscillating = false;
        position_control_start();
    }
}

static void set_oscillation_target(bool upper)
{
    float target = upper ? POSITION_MAX_CM : POSITION_MIN_CM;

    if (position_control_set_target(target))
    {
        if (!position_control_start())
        {
            oscillating = false;
            send_text("No se pudo iniciar el movimiento\r\n");
        }
    }
}

static void print_status(void)
{
    position_sample_t p = position_control_get_sample();
    motor_sample_t m = motor_get_sample();
    vl53l0x_sample_t h = vl53l0x_get_sample();

    char line[96];
    int n;

    if (!h.valid)
    {
        send_text("VL53L0X: medicion invalida\r\n");
        return;
    }

    n = snprintf(
        line,
        sizeof(line),
        "OSC:%s D:%.1f T:%.1f E:%.1f PWM:%d LIM:%d %s\r\n",
        oscillating ? "ON" : "OFF",
        (double)p.measured_cm,
        (double)p.target_cm,
        (double)p.error_cm,
        m.applied,
        p.duty_limit,
        status_text(p.status)
    );

    if (n > 0 && (size_t)n < sizeof(line))
        usb_serial_try_write(line, (size_t)n);
}

static void process_command(char c)
{
    position_sample_t p = position_control_get_sample();

    switch (c)
    {
        case 'e':
        case 'E':
            oscillating = true;
            target_is_upper = true;
            send_text("Oscilacion iniciada\r\n");
            set_oscillation_target(true);
            break;

        case 'x':
        case 'X':
        case '0':
            oscillating = false;
            position_control_stop();
            send_text("Motor detenido\r\n");
            break;

        case 'p':
        case 'P':
            receiving_target = true;
            command_index = 0;
            command_overflow = false;
            send_text("Ingrese objetivo en cm y presione Enter\r\n");
            break;

        case '+':
            position_control_set_duty_limit(p.duty_limit + POSITION_DUTY_STEP);
            send_text("Limite PWM aumentado\r\n");
            break;

        case '-':
            position_control_set_duty_limit(p.duty_limit - POSITION_DUTY_STEP);
            send_text("Limite PWM disminuido\r\n");
            break;

        case 'm':
        case 'M':
            position_control_set_duty_limit(POSITION_MAX_DUTY);
            send_text("Limite PWM maximo\r\n");
            break;

        case 's':
        case 'S':
            print_status();
            break;

        case 'h':
        case 'H':
            main_oscilacion_print_menu();
            break;

        default:
            if (c >= '1' && c <= '9')
            {
                position_control_set_duty_limit((c - '0') * 10);
                send_text("Limite PWM cambiado\r\n");
            }
            break;
    }
}

static void commands_oscilacion_poll(void)
{
    char c;

    for (uint32_t i = 0; i < 8; i++)
    {
        if (!usb_serial_try_read(&c))
            return;

        if (c == 'x' || c == 'X' || c == '0')
        {
            receiving_target = false;
            command_index = 0;
            command_overflow = false;
            oscillating = false;
            position_control_stop();
            send_text("Motor detenido\r\n");
            continue;
        }

        if (receiving_target)
        {
            if (c == '\r' || c == '\n')
            {
                process_target();
                receiving_target = false;
                command_index = 0;
                command_overflow = false;
            }
            else if (command_index < sizeof(command_buffer) - 1)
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

static void oscillation_control_poll(void)
{
    if (!oscillating)
        return;

    position_sample_t p = position_control_get_sample();

    if (p.status == POSITION_REACHED)
    {
        recovering_from_limit = false;
        target_is_upper = !target_is_upper;
        set_oscillation_target(target_is_upper);
        return;
    }

    if (p.status == POSITION_LIMIT_FAULT)
    {
        if (recovering_from_limit)
            return;

        target_is_upper = p.measured_cm < POSITION_MIN_CM;
        send_text(target_is_upper
            ? "Limite inferior detectado: invirtiendo hacia superior\r\n"
            : "Limite superior detectado: invirtiendo hacia inferior\r\n");

        recovering_from_limit = true;
        oscillating = true;
        set_oscillation_target(target_is_upper);
        return;
    }

    if (p.status == POSITION_SENSOR_FAULT ||
        p.status == POSITION_TIMEOUT)
    {
        oscillating = false;
        send_text("Oscilacion detenida por seguridad\r\n");
        print_status();
    }

    recovering_from_limit = false;
}

static void telemetry_oscilacion_poll(void)
{
    static uint64_t last_print = 0;
    uint64_t now = time_us_64();

    if (now - last_print < OSCILACION_TELEMETRY_US)
        return;

    last_print = now;
    print_status();
}

int main(void)
{
    motor_init();
    vl53l0x_init();
    position_control_init();
    usb_serial_init();

    send_text("Programa main_oscilacion listo. Presione h para ayuda.\r\n");

    while (true)
    {
        vl53l0x_poll();
        usb_serial_poll();

        if (!usb_serial_is_connected())
        {
            oscillating = false;
            position_control_stop();
            receiving_target = false;
            command_index = 0;
            command_overflow = false;
            motor_poll();
            continue;
        }

        commands_oscilacion_poll();
        position_control_poll();
        oscillation_control_poll();
        motor_poll();
        telemetry_oscilacion_poll();
    }

    return 0;
}
