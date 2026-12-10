#include "app/commands.h"
#include "config.h"
#include "drivers/motor.h"
#include "communication/usb_serial.h"
#include "drivers/encoder_omron.h"

_Static_assert(USB_COMMAND_BUDGET > 0u, "USB_COMMAND_BUDGET debe ser positivo");

void commands_poll(void)
{
    for (unsigned i = 0; i < USB_COMMAND_BUDGET; ++i) {
        char c;
        if (!usb_serial_try_read(&c)) return;

#if ENABLE_OMRON
        if (c == COMMAND_ZERO_OMRON || c == COMMAND_ZERO_OMRON_ALT) {
            // El usuario debe mantener el eje inmovil en la referencia.
            encoder_omron_zero();
            static const char msg[] = "Cero OMRON calibrado\r\n";
            (void)usb_serial_try_write(msg, sizeof msg - 1u);
        }
#endif
#if ENABLE_MOTOR
        motor_sample_t m = motor_get_sample();
        if(c=='e') motor_arm();
        if(c=='x' || c=='b') motor_stop();
        if(c=='f') motor_set_command(MOTOR_STEP_DUTY);
        if(c=='r') motor_set_command(-(int)MOTOR_STEP_DUTY);
        if(c=='+') motor_set_command(m.target+(int)MOTOR_STEP_DUTY);
        if(c=='-') motor_set_command(m.target-(int)MOTOR_STEP_DUTY);
        if(c=='k') motor_set_command(m.target);
        if(c=='0') motor_set_command(0);
#endif
        // Ignorar CR/LF y comandos desconocidos. Agregar otros comandos aqui.
    }
}
