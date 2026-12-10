# Zenit

## Descripción del Proyecto
**Zenit** es un sistema mecatrónico diseñado para la estabilización dinámica de un péndulo invertido doble (con posible escalabilidad a triple) montado sobre un carro móvil. 

El sistema físico consiste en un chasis construido con perfiles de aluminio y soportes diseñados en CAD e impresos en 3D. Sobre este riel lineal se desplaza un carro accionado por un motor (motor DC con encoder o motor paso a paso) mediante una transmisión de correa dentada GT2 y poleas de aluminio. La integración de múltiples péndulos a través de eslabones articulados incrementa la complejidad del modelo y exige el control de un sistema altamente inestable.

Para la retroalimentación del sistema, se emplearán encoders rotativos incrementales de alta precisión (resolución inferior a 1 grado) ubicados en cada articulación del péndulo para medir los ángulos relativos, además del sensado necesario para rastrear la posición lineal y velocidad del carro. El procesamiento central estará a cargo de un microcontrolador Raspberry Pi Pico, el cual adquirirá los datos de los pulsos en tiempo real para estimar el vector de estado completo del sistema.

La estrategia de estabilización se fundamenta en el algoritmo de control óptimo LQR (Linear Quadratic Regulator). El sistema se modelará matemáticamente en el espacio de estados alrededor de su punto de equilibrio vertical inestable. Con base en las matrices de estado, el microcontrolador calculará de manera continua el esfuerzo de control necesario. Esta señal se traducirá en comandos PWM y de dirección enviados al driver de potencia, generando la aceleración y tracción exacta en el carro para contrarrestar la inercia de caída de los múltiples eslabones y mantener todo el conjunto balanceado.

## Motivación
Nuestra motivación principal para este proyecto es el profundo interés de enfocar nuestra carrera hacia la rama de control y automatización de sistemas. Escalar un péndulo invertido clásico a una configuración doble o triple no solo es un reto visualmente impactante, sino que representa un desafío oportuno para desarrollar nuestras capacidades y adquirir más experiencia en esta rama, pues nos permite consolidar de forma práctica conceptos de modelado de sistemas dinámicos complejos, sintonización de algoritmos de control óptimo, procesamiento de señales digitales y arquitectura de hardware.

## Repositorio de GitHub
Toda la documentación técnica, código fuente, modelos 3D y reportes de avance de este proyecto de aula serán consignados y actualizados en el siguiente repositorio público:

* **Enlace al Repositorio:** [https://github.com/danest18/Coyote_Project_D3.git](https://github.com/danest18/Coyote_Project_D3.git)
