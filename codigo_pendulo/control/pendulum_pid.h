#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef enum {
    PID_STOPPED, PID_RUNNING, PID_NEED_ZERO, PID_ENCODER_FAULT,
    PID_TOF_FAULT, PID_RAIL_LIMIT, PID_ANGLE_LIMIT, PID_TIMING_FAULT
} pid_status_t;

typedef struct {
    float angle_deg, omega_deg_s;
    float wall_raw_cm, wall_cm, axis_cm, x_cm, velocity_cm_s;
    float reference_deg;
    float kp, ki, kd, kx, kv;
    int command, duty_limit;
    bool position_valid, active;
    pid_status_t status;
} pid_sample_t;

void pendulum_pid_init(void);
void pendulum_pid_poll(void);
bool pendulum_pid_start(void);
void pendulum_pid_stop(void);
void pendulum_pid_set_duty_limit(int duty);
bool pendulum_pid_set_gain(char name, float value);
pid_sample_t pendulum_pid_get_sample(void);
