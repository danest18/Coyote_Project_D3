#pragma once
#include "configs/omron_config.h"
#include "configs/usb_config.h"
#include "configs/motor_config.h"
#include "configs/vl53l0x_config.h"
#include "configs/positions_config.h"
#include "configs/pid_config.h"
#ifndef ENABLE_OMRON
#define ENABLE_OMRON 1
#endif
#ifndef ENABLE_VL53L0X
#define ENABLE_VL53L0X 1
#endif
#ifndef ENABLE_MOTOR
#define ENABLE_MOTOR 0
#endif
#define ENABLE_COMMANDS 1
#define ENABLE_TELEMETRY 1
