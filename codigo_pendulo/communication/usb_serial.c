#include "communication/usb_serial.h"
#include "config.h"
#include <stdint.h>
#include "bsp/board_api.h"
#include "tusb.h"

static bool initialized;

bool usb_serial_init(void)
{
    board_init();
    initialized = tud_init(USB_CDC_RHPORT);
    return initialized;
}

void usb_serial_poll(void)
{
    if (initialized)
        tud_task_ext(0, false); // timeout 0: no esperar nuevos eventos
}

bool usb_serial_is_connected(void)
{
    return initialized && tud_cdc_connected();
}

bool usb_serial_try_read(char *character)
{
    if (!character || !initialized || !tud_cdc_available()) return false;
    int c = tud_cdc_read_char();
    if (c < 0) return false;
    *character = (char)c;
    return true;
}

bool usb_serial_try_write(const char *data, size_t length)
{
    if (!data || length == 0 || length > USB_CDC_TX_BUFFER_BYTES ||
        !usb_serial_is_connected()) return false;
    if (tud_cdc_write_available() < (uint32_t)length) return false;

    uint32_t written = tud_cdc_write(data, (uint32_t)length);
    tud_cdc_write_flush();
    return written == (uint32_t)length;
}
