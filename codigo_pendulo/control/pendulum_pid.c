#include "config.h"
#include "control/pendulum_pid.h"
#include "drivers/encoder_omron.h"
#include "drivers/vl53l0x.h"
#include "drivers/motor.h"
#include "pico/stdlib.h"
#include <math.h>
#include <stdlib.h>

static pid_sample_t p;
static float history[3], median_cm, integral;
static unsigned history_count, history_index;
static uint32_t last_sequence, last_reference;
static uint64_t last_position_us, last_tick;
static int64_t previous_counts;
static bool have_angle;

static float clampf(float x, float lo, float hi)
{
    return x < lo ? lo : x > hi ? hi : x;
}

static float median3(float a, float b, float c)
{
    if (a > b) { float t = a; a = b; b = t; }
    if (b > c) { float t = b; b = c; c = t; }
    return a > b ? a : b;
}

static void stop(pid_status_t status)
{
    motor_stop();
    p.active = false;
    p.command = 0;
    p.reference_deg = 0.0f;
    integral = 0.0f;
    p.status = status;
}

// Ejecutar en polling; una muestra por interrupcion de GPIO1 procesada.
static void position_poll(uint64_t now)
{
    if (p.position_valid && now - last_position_us > PID_TOF_TIMEOUT_US) {
        p.position_valid = false;
        history_count = history_index = 0;
        p.velocity_cm_s = 0.0f;
    }
    vl53l0x_sample_t h = vl53l0x_get_sample();
    if (h.sequence == last_sequence) return;
    last_sequence = h.sequence;
    p.wall_raw_cm = h.valid ? h.distance_cm : -1.0f;
    if (!h.valid || !isfinite(h.distance_cm) ||
        h.distance_cm < PID_TOF_PLAUSIBLE_MIN_CM ||
        h.distance_cm > PID_TOF_PLAUSIBLE_MAX_CM ||
        now - h.timestamp_us > PID_TOF_TIMEOUT_US) return;

    // No mezclar muestras muy antiguas durante la inicializacion del filtro.
    if (history_count && !p.position_valid &&
        h.timestamp_us - last_position_us > PID_TOF_TIMEOUT_US) {
        history_count = history_index = 0;
    }
    history[history_index] = h.distance_cm;
    history_index = (history_index + 1u) % 3u;
    if (history_count < 3u) ++history_count;
    if (history_count < 3u) {
        last_position_us = h.timestamp_us;
        return;
    }
    median_cm = median3(history[0], history[1], history[2]);
    if (!p.position_valid) {
        p.wall_cm = median_cm;
        p.velocity_cm_s = 0.0f;
    } else {
        float old = p.wall_cm;
        p.wall_cm += PID_POSITION_ALPHA * (median_cm - p.wall_cm);
        float dt = (h.timestamp_us - last_position_us) * 1e-6f;
        if (dt > 0.0f) {
            float velocity = (p.wall_cm - old) / dt;
            p.velocity_cm_s += PID_VELOCITY_ALPHA * (velocity - p.velocity_cm_s);
        }
    }
    p.axis_cm = p.wall_cm + PID_AXIS_OFFSET_CM;
    p.x_cm = p.axis_cm - (PID_WALL_CENTER_CM + PID_AXIS_OFFSET_CM);
    last_position_us = h.timestamp_us;
    p.position_valid = true;
}

static bool inside_rail(void)
{
    float lo = PID_WALL_MIN_CM + PID_GUARD_CM;
    float hi = PID_WALL_MAX_CM - PID_GUARD_CM;
    // Mediana sin suavizar para que el filtro exponencial no retrase la protección.
    return median_cm > lo && median_cm < hi && p.wall_cm > lo && p.wall_cm < hi;
}

static int limit_rail_command(int duty)
{
    if (!p.position_valid) return 0;

    float lo = PID_WALL_MIN_CM + PID_GUARD_CM;
    float hi = PID_WALL_MAX_CM - PID_GUARD_CM;

    // duty positivo = movimiento hacia pared/distancia decreciente.
    // duty negativo = movimiento hacia pared/distancia creciente.
    if (p.wall_cm <= lo && duty > 0) return 0;
    if (p.wall_cm >= hi && duty < 0) return 0;
    return duty;
}

void pendulum_pid_init(void)
{
    p = (pid_sample_t){ .wall_raw_cm = -1.0f,
                        .duty_limit = PID_INITIAL_DUTY_LIMIT,
                        .kp = PID_KP,
                        .ki = PID_KI,
                        .kd = PID_KD,
                        .kx = PID_KX,
                        .kv = PID_KV,
                        .status = PID_STOPPED };
    history_count = history_index = 0;
    last_sequence = last_reference = 0;
    last_position_us = 0;
    have_angle = false;
    last_tick = time_us_64();
    integral = 0.0f;
    motor_stop();
}

bool pendulum_pid_set_gain(char name, float value)
{
    if (!isfinite(value) || value < 0.0f) return false;
    switch (name) {
    case 'P': if (value <= 20.0f) { p.kp = value; return true; } break;
    case 'I': if (value <= 5.0f) { p.ki = value; integral = 0.0f; return true; } break;
    case 'D': if (value <= 5.0f) { p.kd = value; return true; } break;
    case 'X': if (value <= 2.0f) { p.kx = value; return true; } break;
    case 'V': if (value <= 1.0f) { p.kv = value; return true; } break;
    }
    return false;
}

void pendulum_pid_set_duty_limit(int duty)
{
    p.duty_limit = (int)clampf((float)duty, 0.0f, (float)MOTOR_MAX_DUTY);
    if (!p.duty_limit) pendulum_pid_stop();
}

void pendulum_pid_poll(void)
{
    uint64_t now = time_us_64();
    position_poll(now);
    omron_sample_t o = encoder_omron_get_sample();
    if (o.valid) p.angle_deg = PID_ANGLE_SIGN * o.angle_deg;

    if (p.active) {
        if (!motor_get_sample().armed) { stop(PID_TIMING_FAULT); return; }
        if (!o.valid || o.reference_id != last_reference || !o.reference_confirmed) {
            stop(PID_ENCODER_FAULT); return;
        }
        if (!p.position_valid) { stop(PID_TOF_FAULT); return; }
        if (fabsf(p.angle_deg) > PID_FALL_ANGLE_DEG) { stop(PID_ANGLE_LIMIT); return; }
        if (now - last_tick > PID_MAX_DT_US) { stop(PID_TIMING_FAULT); return; }

        // No desarmar al llegar a la guarda: filtrar la dirección que
        // empuja fuera permite que el péndulo vuelva a mover el carro.
        p.status = inside_rail() ? PID_RUNNING : PID_RAIL_LIMIT;
    }

    if (now - last_tick < PID_PERIOD_US) return;
    if (!o.valid || o.pending_events) {
        if (!o.valid) {
            have_angle = false;
        } else if (p.active) {
            motor_set_command(0);
        }
        return;
    }
    float dt = (now - last_tick) * 1e-6f;
    last_tick = now;
    if (!have_angle || last_reference != o.reference_id || dt > PID_MAX_DT_US*1e-6f) {
        p.omega_deg_s = 0.0f;
        have_angle = true;
    } else {
        float omega = PID_ANGLE_SIGN * (float)(o.counts - previous_counts) *
                      (360.0f / (float)OMRON_CPR) / dt;
        p.omega_deg_s += PID_OMEGA_ALPHA * (omega - p.omega_deg_s);
    }
    previous_counts = o.counts;
    last_reference = o.reference_id;
    if (!p.active) return;

    // Lazo exterior lento, limitado; derivada angular sobre la medicion.
    p.reference_deg = clampf(-p.kx*p.x_cm - p.kv*p.velocity_cm_s,
                             -PID_TILT_LIMIT_DEG, PID_TILT_LIMIT_DEG);
    float error = p.angle_deg - p.reference_deg;
    float pd = p.kp*error + p.kd*p.omega_deg_s;
    float candidate = clampf(integral + p.ki*error*dt, -PID_I_LIMIT, PID_I_LIMIT);
    float limit = (float)p.duty_limit;
    float proposed = pd + candidate;
    if (fabsf(proposed) <= limit || (proposed > limit && error < 0.0f) ||
        (proposed < -limit && error > 0.0f)) integral = candidate;
    float u = clampf(pd + integral, -limit, limit);
    int duty = (int)lroundf(u);
    if (duty && abs(duty) < PID_MIN_DUTY) {
        int minimum = PID_MIN_DUTY < p.duty_limit ? PID_MIN_DUTY : p.duty_limit;
        duty = duty > 0 ? minimum : -minimum;
    }
    // u positivo mueve hacia distancia creciente. Motor: positivo = forward.
    p.command = -duty;
    p.command = limit_rail_command(p.command);
    motor_set_command(p.command);
}

pid_sample_t pendulum_pid_get_sample(void) { return p; }

bool pendulum_pid_start(void)
{
    if (p.active) return true;
    omron_sample_t o = encoder_omron_get_sample();
    uint64_t now = time_us_64();
    if (!o.valid) { stop(PID_ENCODER_FAULT); return false; }
    if (!o.reference_confirmed) { stop(PID_NEED_ZERO); return false; }
    if (!p.position_valid || now - last_position_us > PID_TOF_TIMEOUT_US) {
        stop(PID_TOF_FAULT); return false;
    }
    // No desarmar por posición en la guarda. El bloqueo direccional impide
    // continuar hacia fuera y permite avanzar inmediatamente hacia el centro.
    if (fabsf(o.angle_deg) > PID_ARM_ANGLE_DEG || o.pending_events) {
        stop(PID_ANGLE_LIMIT); return false;
    }
    if (p.duty_limit <= 0) { stop(PID_STOPPED); return false; }
    p.angle_deg = PID_ANGLE_SIGN * o.angle_deg;
    p.omega_deg_s = 0.0f;
    previous_counts = o.counts;
    last_reference = o.reference_id;
    have_angle = true;
    last_tick = now;
    integral = 0.0f;
    motor_arm();
    p.active = true;
    p.status = PID_RUNNING;
    return true;
}

void pendulum_pid_stop(void) { stop(PID_STOPPED); }
