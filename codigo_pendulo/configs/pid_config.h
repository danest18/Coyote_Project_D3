#pragma once
#include "configs/positions_config.h"

// =================================================
// CALIBRACION ANGULAR
// =================================================

// Angulo positivo: inclinacion hacia distancia creciente.
#define PID_ANGLE_SIGN             -1

// =================================================
// TEMPORIZACION DEL CONTROL
// =================================================

#define PID_PERIOD_US              5000u   // 200 Hz
#define PID_MAX_DT_US              25000u

#define PID_ARM_ANGLE_DEG          5.0f
#define PID_FALL_ANGLE_DEG         15.0f

// =================================================
// GANANCIAS DEL PID ANGULAR
// =================================================

// Parametros fisicos del pendulo:
// Masa pendulo:          66.8 g
// Masa carro:           190.1 g
// Longitud pendulo:      24.5 cm
// Centro de masa al eje: 14.5 cm
//
// Ganancias candidatas obtenidas mediante simulacion.
// Requieren validacion experimental.

#define PID_KP                     19.5f   // %/deg
#define PID_KI                     0.0f    // %/(deg*s)
#define PID_KD                     0.335f  // %*s/deg

#define PID_I_LIMIT                30.0f    // % de PWM

// =================================================
// CORRECCION DE POSICION DEL CARRO
// =================================================

#define PID_KX                     0.159f  // deg/cm
#define PID_KV                     0.131f  // deg*s/cm

#define PID_TILT_LIMIT_DEG        200.0f

// =================================================
// GEOMETRIA Y LIMITES DEL RECORRIDO
// =================================================

// Distancia de la pared medida por el ToF al eje.
#define PID_AXIS_OFFSET_CM         7.0f

#define PID_WALL_CENTER_CM         ((POSITION_MIN_CM + POSITION_MAX_CM)*0.5f)

#define PID_WALL_MIN_CM            POSITION_MIN_CM
#define PID_WALL_MAX_CM            POSITION_MAX_CM

#define PID_GUARD_CM               1.0f

// =================================================
// FILTRADO Y VALIDACION DEL TOF
// =================================================

#define PID_TOF_PLAUSIBLE_MIN_CM   15.0f
#define PID_TOF_PLAUSIBLE_MAX_CM   60.0f

#define PID_TOF_TIMEOUT_US         150000u

#define PID_POSITION_ALPHA         0.5f
#define PID_VELOCITY_ALPHA         0.35f
#define PID_OMEGA_ALPHA            0.25f

// =================================================
// CONFIGURACION DEL MOTOR
// =================================================

#define PID_INITIAL_DUTY_LIMIT     30
#define PID_MIN_DUTY               0
#define PID_DUTY_STEP              5

// Inhibicion electrica antes de cambiar F/R.
// No garantiza que el rotor este detenido.
#define PID_MOTOR_REVERSE_US       20000u

// =================================================
// TELEMETRIA
// =================================================

#define PID_TELEMETRY_US           20000u  // 50 Hz