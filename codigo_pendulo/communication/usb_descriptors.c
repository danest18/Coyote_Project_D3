#include "config.h"
#include <stdint.h>
#include "tusb.h"
#include "pico/unique_id.h"

// Standard Pico SDK CDC identity, for development on the Pico board.
static const tusb_desc_device_t device_desc = {
    .bLength = sizeof(tusb_desc_device_t),
    .bDescriptorType = TUSB_DESC_DEVICE,
    .bcdUSB = 0x0200,
    .bDeviceClass = TUSB_CLASS_MISC,
    .bDeviceSubClass = MISC_SUBCLASS_COMMON,
    .bDeviceProtocol = MISC_PROTOCOL_IAD,
    .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor = 0x2e8a,
    .idProduct = 0x000a,
    .bcdDevice = 0x0100,
    .iManufacturer = 1,
    .iProduct = 2,
    .iSerialNumber = 3,
    .bNumConfigurations = 1
};

#define CONFIG_LEN (TUD_CONFIG_DESC_LEN + TUD_CDC_DESC_LEN)
static const uint8_t config_desc[] = {
    TUD_CONFIG_DESCRIPTOR(1, 2, 0, CONFIG_LEN, 0, 250),
    TUD_CDC_DESCRIPTOR(0, 0, 0x81, 8, 0x02, 0x82, USB_CDC_EP_BYTES)
};

const uint8_t *tud_descriptor_device_cb(void) {
    return (const uint8_t *)&device_desc;
}

const uint8_t *tud_descriptor_configuration_cb(uint8_t index) {
    (void)index;
    return config_desc;
}

const uint16_t *tud_descriptor_string_cb(uint8_t index, uint16_t langid) {
    (void)langid;
    static uint16_t desc[32];
    static char serial[PICO_UNIQUE_BOARD_ID_SIZE_BYTES * 2 + 1];
    const char *s;
    uint8_t n = 0;
    switch (index) {
        case 0:
            desc[1] = 0x0409;
            n = 1;
            break;
        case 1: s = "Raspberry Pi"; goto copy_string;
        case 2: s = "Pico Encoder"; goto copy_string;
        case 3:
            pico_get_unique_board_id_string(serial, sizeof serial);
            s = serial;
            goto copy_string;
        default: return NULL;
    }
    goto finish;
copy_string:
    while (n < 31 && s[n]) {
        desc[n + 1] = (uint8_t)s[n];
        ++n;
    }
finish:
    desc[0] = (uint16_t)((TUSB_DESC_STRING << 8) | (2u * n + 2u));
    return desc;
}
