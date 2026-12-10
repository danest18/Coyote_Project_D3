#pragma once
#define OMRON_GPIO_A                16u
#define OMRON_GPIO_B                17u
#define OMRON_PPR                   2000u  // AJUSTAR segun etiqueta
#define OMRON_CPR                   (4u * OMRON_PPR)
#define OMRON_SIGN                  1     // +1 o -1
#define OMRON_INTERNAL_PULLUPS      0     // 0: pull-ups externos a 3.3 V
#define OMRON_QUEUE_SIZE            256u  // Potencia de dos; capacidad N-1
#define OMRON_POLL_BUDGET           32u   // Eventos maximos por llamada