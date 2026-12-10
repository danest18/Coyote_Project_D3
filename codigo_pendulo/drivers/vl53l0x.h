#pragma once
#include <stdbool.h>
#include <stdint.h>
typedef enum { VL53L0X_PENDING, VL53L0X_OK, VL53L0X_INIT_ERROR,
    VL53L0X_I2C_ERROR, VL53L0X_TIMEOUT, VL53L0X_RANGE } vl53l0x_status_t;
typedef struct {
    float distance_cm;
    uint16_t distance_mm;
    uint8_t range_status;
    uint32_t period_us, sequence, irq_count;
    uint64_t timestamp_us;
    bool valid;
    vl53l0x_status_t status;
} vl53l0x_sample_t;
void vl53l0x_init(void);
void vl53l0x_poll(void);
vl53l0x_sample_t vl53l0x_get_sample(void);
