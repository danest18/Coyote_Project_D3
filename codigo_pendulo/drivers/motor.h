#ifndef MOTOR_H
#define MOTOR_H
#include <stdbool.h>
#include <stdint.h>
typedef struct { int target; int applied; bool armed; bool waiting; } motor_sample_t;
void motor_init(void);
void motor_poll(void);
void motor_stop(void);
void motor_arm(void);
void motor_set_command(int duty);
motor_sample_t motor_get_sample(void);
#endif
