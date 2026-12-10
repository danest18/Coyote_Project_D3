#include "control/position_control.h"
#include "configs/positions_config.h"
#include "drivers/vl53l0x.h"
#include "drivers/motor.h"
#include "pico/stdlib.h"
#include <math.h>

static float target_cm;
static int duty_limit;
static bool enabled;
static position_status_t status;
static uint64_t move_started;

static void stop_internal(position_status_t new_status)
{
    motor_set_command(0);
    motor_stop();
    enabled = false;
    status = new_status;
}

void position_control_init(void)
{
    target_cm = POSITION_DEFAULT_CM;
    duty_limit = POSITION_INITIAL_DUTY_LIMIT;
    enabled = false;
    status = POSITION_STOPPED;
    move_started = 0;
}

bool position_control_set_target(float target)
{
    if (!isfinite(target) || target < POSITION_MIN_CM || target > POSITION_MAX_CM)
        return false;
    target_cm = target;
    if (enabled)
        move_started = time_us_64();
    return true;
}

void position_control_set_duty_limit(int duty)
{
    if (duty < POSITION_MIN_DUTY)
        duty = POSITION_MIN_DUTY;
    if (duty > POSITION_MAX_DUTY)
        duty = POSITION_MAX_DUTY;
    duty_limit = duty;
}

bool position_control_start(void)
{
    vl53l0x_sample_t h = vl53l0x_get_sample();
    if (!h.valid || time_us_64() - h.timestamp_us > POSITION_SENSOR_TIMEOUT_US)
    {
        stop_internal(POSITION_SENSOR_FAULT);
        return false;
    }
    motor_arm();
    enabled = true;
    status = POSITION_MOVING;
    move_started = time_us_64();
    return true;
}

void position_control_stop(void)
{
    stop_internal(POSITION_STOPPED);
}

void position_control_poll(void)
{
    if (!enabled)
        return;

    uint64_t now = time_us_64();
    vl53l0x_sample_t h = vl53l0x_get_sample();

    if (!h.valid || now - h.timestamp_us > POSITION_SENSOR_TIMEOUT_US)
    {
        stop_internal(POSITION_SENSOR_FAULT);
        return;
    }

    float measured = h.distance_cm;
    bool outside_limits = measured < POSITION_MIN_CM || measured > POSITION_MAX_CM;

    if (outside_limits)
        status = POSITION_LIMIT_FAULT;

    if (now - move_started > POSITION_MOVE_TIMEOUT_US)
    {
        stop_internal(POSITION_TIMEOUT);
        return;
    }

    float error = measured - target_cm;
    if (fabsf(error) <= POSITION_TOLERANCE_CM)
    {
        stop_internal(POSITION_REACHED);
        return;
    }

    int command = (int)(POSITION_KP * error);
    if (command > duty_limit)
        command = duty_limit;
    else if (command < -duty_limit)
        command = -duty_limit;

    if (command > 0 && command < POSITION_MIN_DUTY)
        command = POSITION_MIN_DUTY;
    else if (command < 0 && command > -POSITION_MIN_DUTY)
        command = -POSITION_MIN_DUTY;

    motor_set_command(command);
    status = outside_limits ? POSITION_LIMIT_FAULT : POSITION_MOVING;
}

position_sample_t position_control_get_sample(void)
{
    vl53l0x_sample_t h = vl53l0x_get_sample();
    float measured = h.valid ? h.distance_cm : 0.0f;

    position_sample_t sample;
    sample.target_cm = target_cm;
    sample.measured_cm = measured;
    sample.error_cm = measured - target_cm;
    sample.command = motor_get_sample().target;
    sample.duty_limit = duty_limit;
    sample.enabled = enabled;
    sample.status = status;
    return sample;
}
