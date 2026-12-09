#include "config.h"
#include "drivers/hcsr04.h"
#include "communication/usb_serial.h"
#include "app/commands.h"
#include "app/telemetry.h"
int main(void){
    hcsr04_init();
    usb_serial_init();
    telemetry_init();
    while(true){
    hcsr04_poll();
    usb_serial_poll();
    commands_poll();
    telemetry_poll();
    }
}
