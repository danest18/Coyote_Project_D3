#pragma once
#include <stdbool.h>
#include <stdint.h>
typedef enum { HCSR04_PENDING, HCSR04_OK, HCSR04_TIMEOUT, HCSR04_BAD_EDGE, HCSR04_RANGE, HCSR04_ECHO_HIGH } hcsr04_status_t;
typedef struct { float distance_cm; uint32_t echo_us; uint64_t timestamp_us; uint32_t sequence; bool valid; hcsr04_status_t status; } hcsr04_sample_t;
void hcsr04_init(void);
void hcsr04_poll(void);
hcsr04_sample_t hcsr04_get_sample(void);
