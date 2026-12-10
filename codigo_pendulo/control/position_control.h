#ifndef POSITION_CONTROL_H
#define POSITION_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    POSITION_STOPPED,
    POSITION_MOVING,
    POSITION_REACHED,
    POSITION_SENSOR_FAULT,
    POSITION_LIMIT_FAULT,
    POSITION_TIMEOUT

} position_status_t;

typedef struct
{
    float target_cm;
    float measured_cm;
    float error_cm;

    int command;
    int duty_limit;

    bool enabled;

    position_status_t status;

} position_sample_t;

// Inicializacion
void position_control_init(void);

// Polling del controlador
void position_control_poll(void);

// Configurar objetivo
bool position_control_set_target(float target_cm);

// Configurar limite de velocidad
void position_control_set_duty_limit(int duty);

// Iniciar movimiento
bool position_control_start(void);

// Detener movimiento
void position_control_stop(void);

// Obtener informacion
position_sample_t position_control_get_sample(void);

#endif // POSITION_CONTROL_H