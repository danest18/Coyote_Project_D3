# ZENIT

Control modular de un péndulo invertido sobre carro (simple → doble → triple).

Proyecto de laboratorio — Departamento de Ingeniería Electrónica y Telecomunicaciones, Universidad de Antioquia (2026-2).

**Autores:** Luis Alberto Ardila Páez, Daniel Esteban Tirado Rojas

## Estado actual

Segunda iteración de refinamiento de la idea de proyecto (fases 1 a 3 de la metodología del laboratorio: interpretación y delimitación, especificación de requisitos, planificación de la verificación).

## Estrategia

El proyecto se desarrolla en tres etapas incrementales sobre la misma base mecánica (carro + riel), atendiendo la recomendación del profesor de reducir el riesgo técnico:

* **Etapa A** — Péndulo simple invertido
* **Etapa B** — Péndulo doble invertido
* **Etapa C** — Péndulo triple invertido (objetivo final)

## Requisitos obligatorios de la plataforma

* **Unidad de control: Raspberry Pi Pico (RP2040)** — obligatoria por requisito del curso/laboratorio. Sus 3 canales ADC coinciden con los 3 potenciómetros de articulación, y el bloque PIO decodifica el encoder de posición del carro sin cargar la CPU.

* **Construcción mecánica: impresión 3D + bujes de teflón (PTFE)** — riel, carro, eslabones y bastidor se fabrican en impresión 3D (PLA+/PETG); todas las interfaces de deslizamiento y rotación usan bujes de PTFE prefabricados (autolubricantes, bajo costo, sin mantenimiento). No se permite mecanizado metálico ni mecanizado en caliente de PTFE en el laboratorio.

## Contenido del repositorio

```text
docs/

  ZENIT_Segunda_Iteracion.pdf   # Informe completo (fases 1-3, presupuesto, requisitos, verificación)

  ZENIT_Segunda_Iteracion.tex   # Código fuente LaTeX (IEEEtran)

README.md
```

## Resumen del informe

1. Nombre del proyecto: **ZENIT**

2. Idea depurada del proyecto y cambios respecto a la primera iteración (arquitectura modular e incremental)

3. Viabilidad económica: presupuesto detallado de ~$897.000 COP, dentro del rango disponible del equipo ($800.000–$1.200.000 COP) gracias al uso obligatorio de la Raspberry Pi Pico y la construcción en impresión 3D/PTFE

4. Fase 1 — Interpretación y delimitación (descripción operativa, alcance, actores, entradas/salidas, modos, restricciones, supuestos, preguntas pendientes)

5. Fase 2 — Especificación de requisitos (10 funcionales, 7 no funcionales, 5 ambientales/normativos, con ID, fuente y criterio de verificabilidad)

6. Fase 3 — Planificación de la verificación (método de verificación por requisito, 18 especificaciones de prueba, matriz de trazabilidad requisito–prueba, logística de demostración final)

## Próximos pasos

* Validar experimentalmente la etapa A (péndulo simple) y confirmar la elección de sensor de ángulo (potenciómetro vs. encoder magnético).

* Definir si la ley de control se ejecuta completamente embebida o en esquema híbrido PC + microcontrolador para la etapa C.

* Actualizar este repositorio con el modelo dinámico, el código de control y los resultados de cada etapa a medida que avance el proyecto.
