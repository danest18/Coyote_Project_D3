#include "config.h"
#include "drivers/encoder_omron.h"
#include "communication/usb_serial.h"
#include "app/commands.h"
#include "app/telemetry.h"
int main(void){
    encoder_omron_init();
    usb_serial_init();
    telemetry_init();
    while(true){
    encoder_omron_poll();
    usb_serial_poll();
    commands_poll();
    telemetry_poll();
    }
}
