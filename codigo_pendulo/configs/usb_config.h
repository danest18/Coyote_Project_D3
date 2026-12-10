#pragma once
#define USB_CDC_RHPORT              0u
#define USB_CDC_RX_BUFFER_BYTES     64u
#define USB_CDC_TX_BUFFER_BYTES     64u
#define USB_CDC_EP_BYTES            64u
#define USB_COMMAND_BUDGET          8u    // Caracteres maximos por llamada
#define COMMAND_ZERO_OMRON          'z'
#define COMMAND_ZERO_OMRON_ALT      'Z'
#define TELEMETRY_PERIOD_US         100000u // 100 ms, solo visualizacion
#define TELEMETRY_LINE_BYTES        64u

