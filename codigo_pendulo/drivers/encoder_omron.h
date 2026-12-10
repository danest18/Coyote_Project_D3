#ifndef ENCODER_OMRON_H
#define ENCODER_OMRON_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    OMRON_FAULT_NONE = 0,
    OMRON_FAULT_QUEUE_OVERFLOW,
    OMRON_FAULT_AMBIGUOUS_EDGES,
    OMRON_FAULT_INVALID_TRANSITION
} omron_fault_t;

// Instantanea de la ultima medicion procesada en el polling.
// valid indica ausencia de fallos detectados, no certeza absoluta de posicion.
// reference_confirmed indica que se ha llamado a zero() con referencia fisica.
// counts conserva vueltas completas; los angulos estan en [-180,180) / [-pi,pi).
// reference_id cambia al recalibrar: el estimador debe reiniciar su historial.
// pending_events indica eventos en la cola aun no procesados al tomar la muestra.
typedef struct {
    int64_t counts;
    float angle_deg;
    float angle_rad;
    uint32_t reference_id;
    uint32_t pending_events;
    bool valid;
    bool reference_confirmed;
    omron_fault_t fault;
} omron_sample_t;

// Todas las funciones publicas se usan desde el main, en el nucleo 0.
void encoder_omron_init(void);
void encoder_omron_poll(void);
void encoder_omron_zero(void); // Solo con eje inmovil y referencia conocida
omron_sample_t encoder_omron_get_sample(void);

#endif
