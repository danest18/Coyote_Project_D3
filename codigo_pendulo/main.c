#include "config.h"
#include "drivers/encoder_omron.h"
#include "drivers/hcsr04.h"
#include "drivers/motor.h"
#include "communication/usb_serial.h"
#include "app/commands.h"
#include "app/telemetry.h"
int main(void){
#if ENABLE_MOTOR
    motor_init();
#endif
#if ENABLE_OMRON
    encoder_omron_init();
#endif
#if ENABLE_HCSR04
    hcsr04_init();
#endif
    usb_serial_init();telemetry_init();
    while(true){
#if ENABLE_OMRON
        encoder_omron_poll();
#endif
#if ENABLE_HCSR04
        hcsr04_poll();
#endif
        usb_serial_poll();
#if ENABLE_MOTOR
        if(!usb_serial_is_connected())motor_stop();
#endif
        commands_poll();
#if ENABLE_MOTOR
        if(!usb_serial_is_connected())motor_stop();
        motor_poll();
#endif
        telemetry_poll();
    }
}
