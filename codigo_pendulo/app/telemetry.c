#include "app/telemetry.h"
#include "config.h"
#include "communication/usb_serial.h"
#include "drivers/encoder_omron.h"
#include "drivers/hcsr04.h"
#include "drivers/motor.h"
#include "pico/stdlib.h"
#include <stdio.h>
static uint64_t last_print;
void telemetry_init(void){last_print=time_us_64();}
static void send(const char *line,int n){if(n>0 && n<TELEMETRY_LINE_BYTES)usb_serial_try_write(line,(size_t)n);}
void telemetry_poll(void){
    uint64_t now=time_us_64();if(now-last_print<TELEMETRY_PERIOD_US)return;last_print=now;
    if(!usb_serial_is_connected())return;
    char line[TELEMETRY_LINE_BYTES];int n;
#if ENABLE_OMRON
    omron_sample_t o=encoder_omron_get_sample();
    if(!o.valid)n=snprintf(line,sizeof line,"OMRON error %d; z para calibrar\r\n",o.fault);
    else if(!o.pending_events)n=snprintf(line,sizeof line,"Angulo: %.3f grados%s\r\n",(double)o.angle_deg,o.reference_confirmed?"":" (provisional)");
    else n=0;
    send(line,n);
#endif
#if ENABLE_HCSR04
    hcsr04_sample_t h=hcsr04_get_sample();
    if(h.valid)n=snprintf(line,sizeof line,"Distancia: %.2f cm | Echo: %lu us\r\n",(double)h.distance_cm,(unsigned long)h.echo_us);
    else {
        const char *reason="pendiente";
        switch(h.status){
            case HCSR04_TIMEOUT: reason="timeout";break;
            case HCSR04_BAD_EDGE: reason="flancos invalidos";break;
            case HCSR04_RANGE: reason="fuera de rango";break;
            case HCSR04_ECHO_HIGH: reason="ECHO alto";break;
            default: break;
        }
        n=snprintf(line,sizeof line,"HC-SR04: %s\r\n",reason);
    }
    send(line,n);
#endif
#if ENABLE_MOTOR
    motor_sample_t m=motor_get_sample();
    n=snprintf(line,sizeof line,"Motor: %d/%d %% %s\r\n",m.applied,m.target,m.armed?(m.waiting?"ESPERA":"ARMADO"):"OFF");send(line,n);
#endif
}
