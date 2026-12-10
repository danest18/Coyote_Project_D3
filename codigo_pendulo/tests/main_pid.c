#include "config.h"
#include "control/pendulum_pid.h"
#include "drivers/encoder_omron.h"
#include "drivers/vl53l0x.h"
#include "drivers/motor.h"
#include "communication/usb_serial.h"
#include "pico/stdlib.h"
#include <stdio.h>
#include <string.h>
#include <ctype.h>
#include <stdlib.h>
#include <math.h>

static char command_line[48];
static unsigned command_line_len;

static void send(const char *s) { (void)usb_serial_try_write(s, strlen(s)); }

static const char *status_text(pid_status_t s)
{
    switch (s) {
    case PID_RUNNING: return "RUN";
    case PID_NEED_ZERO: return "ZERO";
    case PID_ENCODER_FAULT: return "ENC";
    case PID_TOF_FAULT: return "TOF";
    case PID_RAIL_LIMIT: return "LIM";
    case PID_ANGLE_LIMIT: return "ANGLE";
    case PID_TIMING_FAULT: return "LATE";
    default: return "OFF";
    }
}

static void print_status(void)
{
    pid_sample_t p = pendulum_pid_get_sample();
    motor_sample_t m = motor_get_sample();
    char line[USB_CDC_TX_BUFFER_BYTES + 1u];
    int n = snprintf(line, sizeof line,
        "%lu,A%.1f,W%.1f,D%.1f,X%.1f,V%.1f,R%.1f,U%d,T%d,P%d,%s,%s\r\n",
        (unsigned long)(uint32_t)(time_us_64()/1000u),
        (double)p.angle_deg, (double)p.omega_deg_s,
        (double)(p.position_valid ? p.wall_cm : -1.0f),
        (double)(p.position_valid ? p.axis_cm : -1.0f),
        (double)p.velocity_cm_s, (double)p.reference_deg,
        p.command, m.target, m.applied, m.armed ? "ARM" : "OFF",
        status_text(p.status));
    if (n > 0 && (size_t)n < sizeof line)
        (void)usb_serial_try_write(line, (size_t)n);

    n = snprintf(line, sizeof line,
        "KP:%.2f | KI:%.2f | KD:%.2f | KX:%.2f | KV:%.2f\r\n",
        (double)p.kp, (double)p.ki, (double)p.kd,
        (double)p.kx, (double)p.kv);
    if (n > 0 && (size_t)n < sizeof line)
        (void)usb_serial_try_write(line, (size_t)n);
}

static void process_pid_command(char *line)
{
    while (*line == ' ') ++line;
    size_t len = strlen(line);
    while (len && (line[len-1] == ' ' || line[len-1] == '\r' || line[len-1] == '\n')) {
        line[--len] = '\0';
    }
    if (!len) return;

    pid_sample_t p = pendulum_pid_get_sample();

    const char *separator = strpbrk(line, "=:");
    if (!separator) {
        const char *space = strchr(line, ' ');
        separator = space;
    }

    if (separator) {
        char name[3] = {0};
        size_t name_len = (size_t)(separator - line);
        if (name_len > 2u) name_len = 2u;
        for (size_t i = 0; i < name_len; ++i) name[i] = (char)toupper((unsigned char)line[i]);

        const char *value_text = separator + 1;
        while (*value_text == ' ') ++value_text;
        char *end = NULL;
        float value = strtof(value_text, &end);
        if (end == value_text || !isfinite(value)) {
            send("Valor invalido. Use KP=2.0, KI=0.0, KD=0.15, KX=0.10 o KV=0.02\r\n");
            return;
        }

        char gain = '\0';
        if (!strcmp(name, "KP") || !strcmp(name, "P")) gain = 'P';
        else if (!strcmp(name, "KI") || !strcmp(name, "I")) gain = 'I';
        else if (!strcmp(name, "KD") || !strcmp(name, "D")) gain = 'D';
        else if (!strcmp(name, "KX") || !strcmp(name, "X")) gain = 'X';
        else if (!strcmp(name, "KV") || !strcmp(name, "V")) gain = 'V';

        if (gain && pendulum_pid_set_gain(gain, value)) {
            p = pendulum_pid_get_sample();
            char reply[48];
            int n = snprintf(reply, sizeof reply,
                "KP=%.3f KI=%.3f KD=%.3f KX=%.3f KV=%.3f\r\n",
                (double)p.kp, (double)p.ki, (double)p.kd,
                (double)p.kx, (double)p.kv);
            if (n > 0 && (size_t)n < sizeof reply)
                (void)usb_serial_try_write(reply, (size_t)n);
        } else {
            send("Ganancia fuera de rango o nombre desconocido\r\n");
        }
        return;
    }

    char c = (char)toupper((unsigned char)line[0]);
    if (len == 1u) {
        switch (c) {
        case 'Z':
            if (!p.active) { encoder_omron_zero(); send("Cero calibrado\r\n"); }
            else send("Apagar con x antes de calibrar\r\n");
            break;
        case 'E':
            if (pendulum_pid_start()) send("PID ON\r\n");
            else print_status();
            break;
        case 'X': case '0': pendulum_pid_stop(); break;
        case '+': pendulum_pid_set_duty_limit(p.duty_limit + PID_DUTY_STEP); break;
        case '-': pendulum_pid_set_duty_limit(p.duty_limit - PID_DUTY_STEP); break;
        case 'M': pendulum_pid_set_duty_limit(MOTOR_MAX_DUTY); break;
        case 'S': print_status(); break;
        case 'H':
            send("z:cero e:inicio x/0:stop +/-:PWM 1-5:limite m:max s:estado\r\n");
            send("KP=2.0 | KI=0.0 | KD=0.15 | KX=0.10 | KV=0.02\r\n");
            break;
        default:
            if (line[0] >= '1' && line[0] <= '5')
                pendulum_pid_set_duty_limit((line[0]-'0')*10);
            break;
        }
    }
}

static void commands_pid_poll(void)
{
    char c;
    for (unsigned i = 0; i < USB_COMMAND_BUDGET && usb_serial_try_read(&c); ++i) {
        if (c == '\r' || c == '\n') {
            if (command_line_len) {
                command_line[command_line_len] = '\0';
                process_pid_command(command_line);
                command_line_len = 0;
            }
            continue;
        }
        if (c == '\b' || c == 127) {
            if (command_line_len) --command_line_len;
            continue;
        }
        if (c >= 32 && c <= 126 && command_line_len < sizeof(command_line)-1u) {
            command_line[command_line_len++] = c;
            if (command_line_len == 1u && c != '=') {
                char one[2] = { c, '\0' };
                char upper = (char)toupper((unsigned char)c);
                if (upper == 'Z' || upper == 'E' || upper == 'X' || c == '0' ||
                    c == '+' || c == '-' || upper == 'M' || upper == 'S' || upper == 'H' ||
                    (c >= '1' && c <= '5')) {
                    process_pid_command(one);
                    command_line_len = 0;
                }
            }
        }
    }
}

int main(void)
{
    motor_init();
    encoder_omron_init();
    vl53l0x_init();
    pendulum_pid_init();
    usb_serial_init();
    uint64_t last_print = time_us_64();
    while (true) {
        encoder_omron_poll();
        vl53l0x_poll();
        usb_serial_poll();
        if (!usb_serial_is_connected()) {
            if (pendulum_pid_get_sample().active) pendulum_pid_stop();
        } else commands_pid_poll();
        pendulum_pid_poll();
        motor_poll();
        uint64_t now = time_us_64();
        if (now - last_print >= PID_TELEMETRY_US) {
            last_print = now;
            if (usb_serial_is_connected()) print_status();
        }
    }
}
