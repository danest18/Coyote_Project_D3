#include "drivers/hcsr04.h"
#include "config.h"
#include "pico/stdlib.h"
#include "hardware/irq.h"
#include "hardware/sync.h"
#include "hardware/structs/io_bank0.h"
#define REG (HCSR04_GPIO_ECHO / 8u)
#define RISE ((uint32_t)GPIO_IRQ_EDGE_RISE << (4u*(HCSR04_GPIO_ECHO%8u)))
#define FALL ((uint32_t)GPIO_IRQ_EDGE_FALL << (4u*(HCSR04_GPIO_ECHO%8u)))
#define MASK (RISE|FALL)
_Static_assert(HCSR04_PERIOD_US > HCSR04_TIMEOUT_US + HCSR04_TRIGGER_US, "Periodo insuficiente");
static volatile uint32_t flags, rise_us, fall_us;
static volatile bool duplicate;
static enum { IDLE, TRIGGER, WAIT_ECHO } state;
static uint64_t started, trigger_at, wait_at;
static bool seen_rise;
static uint32_t rise;
static hcsr04_sample_t sample;
// Captura minima: banderas y marcas temporales, sin calculos.
static void echo_isr(void) {
    uint32_t f=io_bank0_hw->proc0_irq_ctrl.ints[REG]&MASK;
    if(!f)return;
    uint32_t t=time_us_32();
    io_bank0_hw->intr[REG]=f;
    if(flags&f)duplicate=true;
    if(f&RISE)rise_us=t;
    if(f&FALL)fall_us=t;
    if(f==MASK)duplicate=true;
    flags|=f;
}
static void clear_events(void) {
    uint32_t irq=save_and_disable_interrupts();
    flags=0;duplicate=false;io_bank0_hw->intr[REG]=MASK;
    restore_interrupts(irq);
}
static void finish(hcsr04_status_t status,uint32_t width) {
    sample.status=status;sample.valid=status==HCSR04_OK;
    sample.echo_us=width;sample.distance_cm=sample.valid?width*HCSR04_SOUND_M_S/20000.0f:0.0f;
    sample.timestamp_us=time_us_64();sample.sequence++;state=IDLE;
}
void hcsr04_init(void) {
    gpio_init(HCSR04_GPIO_TRIG);gpio_put(HCSR04_GPIO_TRIG,0);gpio_set_dir(HCSR04_GPIO_TRIG,GPIO_OUT);
    gpio_init(HCSR04_GPIO_ECHO);gpio_set_dir(HCSR04_GPIO_ECHO,GPIO_IN);gpio_disable_pulls(HCSR04_GPIO_ECHO);
    gpio_add_raw_irq_handler_masked(1u<<HCSR04_GPIO_ECHO,echo_isr);
    clear_events();gpio_set_irq_enabled(HCSR04_GPIO_ECHO,GPIO_IRQ_EDGE_RISE|GPIO_IRQ_EDGE_FALL,true);
    irq_set_enabled(IO_IRQ_BANK0,true);
    state=IDLE;started=time_us_64();sample=(hcsr04_sample_t){.status=HCSR04_PENDING};
}
void hcsr04_poll(void) {
    uint64_t now=time_us_64();
    if(state==IDLE){
        if(now-started<HCSR04_PERIOD_US)return;
        started=now;clear_events();seen_rise=false;
        if(gpio_get(HCSR04_GPIO_ECHO)){finish(HCSR04_ECHO_HIGH,0);return;}
        gpio_put(HCSR04_GPIO_TRIG,1);trigger_at=time_us_64();state=TRIGGER;return;
    }
    if(state==TRIGGER){
        if(now-trigger_at<HCSR04_TRIGGER_US)return;
        wait_at=time_us_64();gpio_put(HCSR04_GPIO_TRIG,0);state=WAIT_ECHO;return;
    }
    uint32_t irq=save_and_disable_interrupts();
    uint32_t f=flags,r=rise_us,d=fall_us;bool bad=duplicate;
    flags=0;duplicate=false;restore_interrupts(irq);
    if(bad){finish(HCSR04_BAD_EDGE,0);return;}
    if(f&RISE){if(seen_rise || (uint32_t)(r-(uint32_t)wait_at)>HCSR04_TIMEOUT_US){finish(HCSR04_BAD_EDGE,0);return;}seen_rise=true;rise=r;}
    if(f&FALL){
        if(!seen_rise){finish(HCSR04_BAD_EDGE,0);return;}
        uint32_t width=d-rise;
        float cm=width*HCSR04_SOUND_M_S/20000.0f;
        if((uint32_t)(d-(uint32_t)wait_at)>HCSR04_TIMEOUT_US){finish(HCSR04_TIMEOUT,0);return;}
        finish(cm>=HCSR04_MIN_CM && cm<=HCSR04_MAX_CM?HCSR04_OK:HCSR04_RANGE,width);return;
    }
    if(now-wait_at>=HCSR04_TIMEOUT_US)finish(HCSR04_TIMEOUT,0);
}
hcsr04_sample_t hcsr04_get_sample(void){return sample;}
