#pragma once

// =================================================
// LIMITES DE DESPLAZAMIENTO
// =================================================

#define POSITION_MIN_CM              17.0f
#define POSITION_MAX_CM              50.0f

#define POSITION_DEFAULT_CM          33.5f

// =================================================
// CONTROL PROPORCIONAL
// =================================================

#define POSITION_KP                  4.0f

#define POSITION_TOLERANCE_CM        0.5f

#define POSITION_MIN_DUTY            15
#define POSITION_MAX_DUTY            50

#define POSITION_INITIAL_DUTY_LIMIT  25
#define POSITION_DUTY_STEP           5

// =================================================
// SEGURIDAD
// =================================================

// Antiguedad maxima de una medicion
#define POSITION_SENSOR_TIMEOUT_US   150000ULL

// Tiempo maximo para alcanzar el objetivo
#define POSITION_MOVE_TIMEOUT_US     20000000ULL

// Margen preventivo respecto a los extremos
#define POSITION_LIMIT_GUARD_CM      0.5f

// =================================================
// TELEMETRIA
// =================================================

#define POSITION_TELEMETRY_US        100000ULL
#define POSITION_COMMAND_BYTES       32u