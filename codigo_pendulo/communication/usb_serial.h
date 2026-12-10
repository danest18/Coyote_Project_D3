#ifndef USB_SERIAL_H
#define USB_SERIAL_H

#include <stdbool.h>
#include <stddef.h>

// No dependencia con drivers ni logica de control. Solo nucleo 0.
bool usb_serial_init(void);
void usb_serial_poll(void);
bool usb_serial_is_connected(void);
bool usb_serial_try_read(char *character);
// Retorna false si no hay espacio/conexion; nunca espera por el host.
bool usb_serial_try_write(const char *data, size_t length);

#endif
