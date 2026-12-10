#include "config.h"
#include "drivers/motor.h"
#include "communication/usb_serial.h"
#include "app/commands.h"
#include "app/telemetry.h"
int main(void){
    motor_init();
    usb_serial_init();
    telemetry_init();
    while(true){
    usb_serial_poll();
    commands_poll();
    if(!usb_serial_is_connected())motor_stop();
    motor_poll();
    telemetry_poll();
    }
}
