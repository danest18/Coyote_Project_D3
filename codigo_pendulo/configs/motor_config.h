#pragma once

#define MOTOR_GPIO_PWM              15u
#define MOTOR_GPIO_DIR              13u
#define MOTOR_GPIO_EN               14u

// Polaridad comprobada experimentalmente

#define MOTOR_EN_RUN_LEVEL          0u
#define MOTOR_EN_STOP_LEVEL         1u

#define MOTOR_DIR_FORWARD_LEVEL     1u
#define MOTOR_DIR_REVERSE_LEVEL     0u

#define MOTOR_PWM_HZ                2000u

#define MOTOR_MAX_DUTY              50u
#define MOTOR_STEP_DUTY             5u

#define MOTOR_REVERSE_WAIT_US       0u
#define MOTOR_COMMAND_TIMEOUT_US    0u // 0 desactiva el desarme por falta de comandos

#define MOTOR_RAMP_PERIOD_US        50000u
#define MOTOR_RAMP_STEP             1u