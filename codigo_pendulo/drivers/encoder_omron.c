#include "drivers/encoder_omron.h"
#include "config.h"

#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/sync.h"
#include "hardware/structs/io_bank0.h"

// Ambas entradas deben compartir el registro de interrupciones para leer
// sus banderas con una sola captura. RP2040: ocho GPIO por registro.
_Static_assert(OMRON_GPIO_A < 30u && OMRON_GPIO_B < 30u,
               "GPIO fuera del rango RP2040");
_Static_assert(OMRON_GPIO_A != OMRON_GPIO_B, "A y B deben ser distintos");
_Static_assert(OMRON_GPIO_A / 8u == OMRON_GPIO_B / 8u,
               "A y B deben estar en el mismo grupo de ocho GPIO");
_Static_assert(OMRON_PPR > 0u && OMRON_PPR <= 536870911u, "PPR invalido");
_Static_assert(OMRON_SIGN == 1 || OMRON_SIGN == -1, "SIGN debe ser +1 o -1");
_Static_assert(OMRON_QUEUE_SIZE >= 2u &&
               (OMRON_QUEUE_SIZE & (OMRON_QUEUE_SIZE - 1u)) == 0u,
               "QUEUE_SIZE debe ser potencia de dos >= 2");
_Static_assert(OMRON_POLL_BUDGET > 0u, "POLL_BUDGET debe ser positivo");

// Macros derivados del hardware; no se ajustan manualmente.
#define IRQ_REGISTER (OMRON_GPIO_A / 8u)
#define FLAG_AT(gpio, edge) ((uint32_t)(edge) << (4u * ((gpio) % 8u)))
#define A_RISE FLAG_AT(OMRON_GPIO_A, GPIO_IRQ_EDGE_RISE)
#define A_FALL FLAG_AT(OMRON_GPIO_A, GPIO_IRQ_EDGE_FALL)
#define B_RISE FLAG_AT(OMRON_GPIO_B, GPIO_IRQ_EDGE_RISE)
#define B_FALL FLAG_AT(OMRON_GPIO_B, GPIO_IRQ_EDGE_FALL)
#define EDGE_MASK (A_RISE | A_FALL | B_RISE | B_FALL)
#define GPIO_EDGES (GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL)
#define QUEUE_MASK (OMRON_QUEUE_SIZE - 1u)

// Productor ISR y consumidor polling: ambos en el nucleo 0.
static volatile uint32_t flags_queue[OMRON_QUEUE_SIZE];
static volatile uint32_t head;
static volatile uint32_t tail;
static volatile bool overflow;

// Estado privado del polling. La ISR nunca modifica estas variables.
static uint8_t previous_ab;
static int64_t total_counts;
static int32_t wrapped_counts;
static float angle_deg;
static float angle_rad;
static uint32_t reference_id;
static bool reference_confirmed;
static omron_fault_t fault;

static const int8_t quadrature[16] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
};

// ISR: captura, reconocimiento y almacenamiento de banderas, nada mas.
static void encoder_isr(void)
{
    uint32_t flags = io_bank0_hw->proc0_irq_ctrl.ints[IRQ_REGISTER] & EDGE_MASK;
    if (!flags) return;

    io_bank0_hw->intr[IRQ_REGISTER] = flags; // W1C: solo banderas propias
    if (overflow) return;

    uint32_t next = (head + 1u) & QUEUE_MASK;
    if (next == tail) {
        overflow = true;
        return;
    }
    flags_queue[head] = flags;
    head = next;
}

static uint8_t read_ab(void)
{
    uint32_t pins = gpio_get_all();
    return (uint8_t)((((pins >> OMRON_GPIO_A) & 1u) << 1) |
                     ((pins >> OMRON_GPIO_B) & 1u));
}

static void reset_reference(bool confirmed)
{
    // Seccion critica corta: el eje debe permanecer inmovil al calibrar.
    uint32_t irq_state = save_and_disable_interrupts();
    head = 0;
    tail = 0;
    overflow = false;
    io_bank0_hw->intr[IRQ_REGISTER] = EDGE_MASK;
    previous_ab = read_ab();
    restore_interrupts(irq_state);

    total_counts = 0;
    wrapped_counts = 0;
    angle_deg = 0.0f;
    angle_rad = 0.0f;
    ++reference_id;
    reference_confirmed = confirmed;
    fault = OMRON_FAULT_NONE;
}

void encoder_omron_zero(void)
{
    reset_reference(true);
}

void encoder_omron_init(void)
{
    gpio_init(OMRON_GPIO_A);
    gpio_init(OMRON_GPIO_B);
    gpio_set_dir(OMRON_GPIO_A, GPIO_IN);
    gpio_set_dir(OMRON_GPIO_B, GPIO_IN);
#if OMRON_INTERNAL_PULLUPS
    gpio_pull_up(OMRON_GPIO_A);
    gpio_pull_up(OMRON_GPIO_B);
#else
    gpio_disable_pulls(OMRON_GPIO_A);
    gpio_disable_pulls(OMRON_GPIO_B);
#endif

    gpio_add_raw_irq_handler_masked((1u << OMRON_GPIO_A) |
                                    (1u << OMRON_GPIO_B), encoder_isr);
    gpio_set_irq_enabled(OMRON_GPIO_A, GPIO_EDGES, true);
    gpio_set_irq_enabled(OMRON_GPIO_B, GPIO_EDGES, true);

    // Cero provisional al arrancar; no equivale a una calibracion fisica.
    reset_reference(false);
    irq_set_enabled(IO_IRQ_BANK0, true);
}

void encoder_omron_poll(void)
{
    if (overflow && fault == OMRON_FAULT_NONE)
        fault = OMRON_FAULT_QUEUE_OVERFLOW;
    if (fault != OMRON_FAULT_NONE || tail == head) return;

    // Bucle acotado: no espera a que lleguen eventos nuevos.
    for (uint32_t i = 0; i < OMRON_POLL_BUDGET && tail != head; ++i) {
        uint32_t flags = flags_queue[tail];
        tail = (tail + 1u) & QUEUE_MASK;
        uint8_t ab = previous_ab;

        switch (flags) {
            case A_RISE: ab |= 2u; break;
            case A_FALL: ab &= (uint8_t)~2u; break;
            case B_RISE: ab |= 1u; break;
            case B_FALL: ab &= (uint8_t)~1u; break;
            default:
                // No conocemos el orden de varios flancos pendientes.
                fault = OMRON_FAULT_AMBIGUOUS_EDGES;
                return;
        }

        int8_t delta = quadrature[(previous_ab << 2) | ab];
        if (delta == 0) {
            fault = OMRON_FAULT_INVALID_TRANSITION;
            return;
        }
        previous_ab = ab;
        int32_t step = OMRON_SIGN * delta;
        total_counts += step;
        wrapped_counts += step;
        if (wrapped_counts >= (int32_t)(OMRON_CPR / 2u))
            wrapped_counts -= (int32_t)OMRON_CPR;
        if (wrapped_counts < -(int32_t)(OMRON_CPR / 2u))
            wrapped_counts += (int32_t)OMRON_CPR;
    }

    angle_deg = (360.0f / (float)OMRON_CPR) * (float)wrapped_counts;
    angle_rad = angle_deg * 0.017453292519943295f;

    if (overflow && fault == OMRON_FAULT_NONE)
        fault = OMRON_FAULT_QUEUE_OVERFLOW;
}

omron_sample_t encoder_omron_get_sample(void)
{
    // Capturar el estado de la cola; no se espera a vaciarla.
    // El productor solo altera head y overflow; el consumidor solo tail.
    uint32_t pending = (head - tail) & QUEUE_MASK;
    omron_fault_t observed_fault = fault;
    if (overflow && observed_fault == OMRON_FAULT_NONE)
        observed_fault = OMRON_FAULT_QUEUE_OVERFLOW;

    return (omron_sample_t) {
        .counts = total_counts,
        .angle_deg = angle_deg,
        .angle_rad = angle_rad,
        .reference_id = reference_id,
        .pending_events = pending,
        .valid = observed_fault == OMRON_FAULT_NONE,
        .reference_confirmed = reference_confirmed,
        .fault = observed_fault
    };
}
