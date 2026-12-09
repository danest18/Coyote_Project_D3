# Firmware V4 - RP2040 / Pico 1

Seleccionar uno de los cuatro targets. Alternativa: cmake -S . -B build -DPICO_SDK_PATH=/ruta/pico-sdk; cmake --build build --target test_hcsr04. Cargar el UF2 correspondiente mediante BOOTSEL. TinyUSB debe estar disponible en el SDK. No activar stdio USB adicional.

Targets: test_omron (solo encoder), test_hcsr04 (solo ultrasonido), test_motor (solo motor), Double_Inverted_Pendulum (ambos sensores, motor excluido). Cada target tiene un main independiente y comparte drivers y comunicacion. No compilar todos los mains en un mismo ejecutable. Los ENABLE se asignan por target en CMake, los parametros en configs/*.h.

Omron: GP16/17, pullups externos 2.2k a 3.3V, alimentacion 5V y GND comun. z calibra con eje inmovil. PPR 600 provisional.
HC-SR04: VCC 5V, GND comun, TRIG GP18 con 10k a GND; ECHO a 2.2k serie, nodo GP19 con 3.3k a GND (3V nominal). No conectar ECHO directo. Medicion cada 65ms, timeout 30ms, 343m/s. Estados 0 pendiente, 1 valido, 2 timeout, 3 flancos invalidos, 4 fuera de rango, 5 ECHO alto antes del disparo. Distancia al reflector, no posicion calibrada del carro. ISR guarda banderas y tiempos, polling calcula distancia. Pulso TRIG minimo 10us, puede alargarse por latencia del bucle. Resolucion temporal limitada por latencia IRQ. No usar como unico sensor de seguridad o realimentacion rapida.
Motor: GP15 SV PWM 2kHz, GP13 F/R, GP14 EN. BRK abierto. EN y F/R requieren interfaz de cierre a COM verificada (GPIO alto activa transistor); no conectar directamente sin verificar tension/corriente. SV 5V segun especificacion aportada; usar adaptador compatible, aunque prueba anterior con 3.3V funciono. Probar desacoplado, corte fisico disponible. e arma, f/r consigna +/-10%, +/- ajustan consigna firmada, k renueva timeout 10s, 0 consigna cero, x/b desarman (sin freno activo). Limite 50%, rampa 1%/50ms, inversion espera 2s sin confirmar parada fisica. USB desconectado ordena parada. No es sistema de seguridad certificado. Mantener driver sin alimentacion al probar sensores.

AS5600 reservado GP6/7; no implementado. No hay finales de carrera ni controlador.
