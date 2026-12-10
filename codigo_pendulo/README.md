# Firmware del pendulo invertido simple - PID

Basado en el ZIP proporcionado con main_oscilacion. Se conservan pruebas y drivers
Omron, VL53L0X, USB y control de posicion. Se elimina el main HC-SR04 obsoleto y
las reservas AS5600. El ejecutable integrado para equilibrio es `main_pid`.

## Compilacion
Conservar pico_sdk_import.cmake y .vscode. Borrar cache/build anterior y configurar
con Pico SDK 2.3.1. Compilar `cmake --build build --target main_pid` y cargar
`main_pid.uf2`. El target Double_Inverted_Pendulum conserva su diagnostico previo.

## Pines y calibracion
Motor F/R GP13, EN GP14 activo bajo, SV GP15 PWM 2 kHz. Forward (positivo en
motor.c) disminuye distancia; Reverse la aumenta. Omron GP16/17, 2000 PPR
configurados, 8000 cuentas/vuelta (verificar etiqueta y giro real). ToF GP18/19
I2C1, GPIO1 activo bajo GP20. Sin cambios electricos. El eje se supone 7 cm mas
lejos del sensor que la pared. Limites pared 25-50 cm; centro 37.5 cm; guarda 1 cm.
Medir centro, limites y signo del desplazamiento. Confirmar que EN queda inactivo
al arrancar. Probar respuestas y frenado del driver a baja potencia; BRK no conectado.

## Uso
Motor inicialmente desarmado. Con carro centrado y pendulo inmovil hacia arriba,
mandar z. Inclinar a mano con motor OFF hacia distancia creciente: A debe aumentar;
si no, invertir PID_ANGLE_SIGN. Comprobar que abajo mide aproximadamente +/-180.
Volver a calibrar arriba. Sostener cerca de la vertical (5 grados max), mandar e.
x/0 desarma, +/- ajusta el limite PWM, 1-5 fijan 10-50%, m maximo, s estado, h ayuda.
No hay swing-up ni rearranque automatico. Para sintonizar cambiar configs/pid_config.h.

Telemetria CSV cada 20 ms (si hay espacio USB):
t [ms desde arranque, uint32], A [deg], W [deg/s], D [cm pared cruda, -1 si invalida],
DF [cm pared filtrada, -1 si caduca], AX [cm al eje, -1 si caduca],
V [cm/s], R [deg referencia], U [PWM solicitado con signo],
PWM [aplicado con signo], STATUS. RUN/OFF/ZERO/ENC/TOF/LIM/ANGLE/LATE.
Los 7 cm se suman para axis_cm; x_cm es relativo al centro.

## Control
PID angular a 200 Hz nominal, dt real; derivada filtrada de cuentas Omron.
Referencia de angulo = saturar(-KX*x-KV*v, +/-3 grados). Integrador limitado;
Ki=0 inicialmente. Ganancias provisionales, no sintonizadas; ensayar con KX=KV=0
primero si se necesita aislar el PD. Distancia: datos validos del driver y 15-60 cm,
mediana de 3, EMA alpha 0.5, derivada filtrada en cada muestra nueva. Si no hay
medicion aceptada por 150 ms, detener. Se detiene por angulo >15 grados, limite
mediana o filtrada (26-49 cm), error Omron, desconexion USB o retraso del lazo.

Solo main_pid omite la rampa de software; espera electrica de 20 ms al invertir.
No garantiza parada mecanica ni que el driver admita inversiones rapidas. Medir
latencia de inversion, zona muerta, velocidad/aceleracion y distancia de frenado;
ajustar guarda y limite PWM. El BLD120A ordena velocidad, no fuerza; no se garantiza
estabilidad. Usar finales de carrera/corte fisico, no confiar solo en ToF o USB.
No se incluyen binarios ni build de Windows. No compilado con Pico SDK real.
