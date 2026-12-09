#pragma once
#include "configs/omron_config.h"
#include "configs/usb_config.h"
#include "configs/motor_config.h"
#include "configs/hcsr04_config.h"
#include "configs/positions_config.h"
#ifndef ENABLE_OMRON
#define ENABLE_OMRON 1
#endif
#ifndef ENABLE_HCSR04
#define ENABLE_HCSR04 1
#endif
#ifndef ENABLE_MOTOR
#define ENABLE_MOTOR 0
#endif
#define ENABLE_COMMANDS 1
#define ENABLE_TELEMETRY 1
#define ENABLE_AS5600 0
#define AS5600_GPIO_SDA 6u
#define AS5600_GPIO_SCL 7u
#define AS5600_I2C_ADDRESS 0x36u
#define CONTROL_PERIOD_US 2000u
