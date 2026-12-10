#include "config.h"
#include "drivers/vl53l0x.h"
#include "communication/usb_serial.h"
#include "app/commands.h"
#include "app/telemetry.h"
int main(void){
    vl53l0x_init();
    usb_serial_init();
    telemetry_init();
    while(true){
    vl53l0x_poll();
    usb_serial_poll();
    commands_poll();
    telemetry_poll();
    }
}
