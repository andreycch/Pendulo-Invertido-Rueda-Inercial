# Péndulo invertido con rueda inercial

Proyecto final del curso Laboratorio de Control Automático (EL-5409) del Instituto Tecnológico de Costa Rica, diciembre de 2026.

El proyecto consistió en diseñar, construir, modelar y controlar un péndulo invertido con rueda de reacción. El objetivo fue llevar el brazo desde cualquiera de sus topes mecánicos hasta la posición vertical superior, mantenerlo en equilibrio y recuperar esa posición ante perturbaciones.

<p align="center">
  <img src="Imagenes/planta_armada.png" alt="Planta física del péndulo invertido con rueda inercial" width="450">
</p>

[Video demostrativo del proyecto en YouTube](https://youtu.be/VEGAzHQIYT0?si=9WI2uhxn-d9lAHcT)

## Descripción de la planta

La planta está formada por un brazo que gira alrededor de un pivote fijo a la base. En su extremo superior se encuentra un motor de corriente continua acoplado a una rueda inercial. Al acelerar o frenar la rueda, el motor genera un torque de reacción sobre el brazo que permite corregir su posición sin accionar directamente el pivote.

Los principales componentes electrónicos utilizados fueron:

| Componente | Función |
| --- | --- |
| ELEGOO Nano V3 (ATmega328P) | Ejecuta el algoritmo de control. |
| Motorreductor GA25-370 de 24 V y 625 rpm en vacío | Acciona la rueda inercial. |
| Codificador magnético AS5600 | Mide la posición angular del brazo. |
| Codificador Hall del motor | Permite medir la velocidad de giro de la rueda. |
| Puente H dual L298N | Controla el sentido de giro y la alimentación del motor mediante PWM. |

Durante el desarrollo del proyecto se diseñó un adaptador para el Arduino Nano en EasyEDA.

- [Diseño del adaptador en EasyEDA](https://oshwlab.com/allizoncm07/project_eaficeqj)
- [Diagrama de conexiones](Electronica/Esquematicos/diagrama_conexiones.png)
- [Diseño mecánico de la planta](Imagenes/Planta%20P%C3%A9ndulo%20Invertido%20con%20Rueda%20Inercial.png)

## Modelado y estrategia de control

El modelo matemático de la planta se obtuvo mediante el método de Lagrange y las ecuaciones eléctricas y mecánicas del motor. Sus parámetros se contrastaron mediante pruebas experimentales de caída libre y excitación del motor, analizadas en MATLAB. También se desarrolló un modelo de la planta en Simulink y Simscape Multibody.

Para estabilizar el péndulo en la posición vertical (0°), se diseñó un controlador por realimentación de estados mediante LQR (*Linear Quadratic Regulator*). El controlador utiliza el ángulo del brazo, su velocidad angular y la velocidad angular de la rueda.

La estrategia de control combina dos etapas:

- **Levantamiento (swing-up):** un supervisor acelera y frena la rueda para llevar el brazo desde el tope mecánico hasta la región de balance.
- **Balance:** el controlador LQR mantiene el brazo cerca de la posición vertical y corrige las desviaciones. Si el brazo cae hasta un tope, el supervisor inicia nuevamente el levantamiento.

El algoritmo final se implementó en el Arduino Nano con un periodo de muestreo de 5 ms. Se diseñó también un observador de Kalman para la simulación, pero se descartó en la planta física porque la estimación de velocidad mediante diferencias finitas filtradas obtuvo un mejor desempeño.

## Resultados experimentales

En las pruebas sobre la planta física se obtuvieron los siguientes resultados:

| Indicador | Resultado |
| --- | --- |
| Tiempo de levantamiento desde los topes | 0.50–0.59 s |
| Error angular medio en régimen permanente | 0.12° desde el tope derecho y −0.05° desde el izquierdo |
| Oscilación angular en régimen permanente | Aproximadamente ±1.2° |
| Velocidad angular media de la rueda | −1.2 rad/s desde el tope derecho y 0.5 rad/s desde el izquierdo |
| Recuperación ante golpes que llevaron el brazo al tope | 3.2–3.4 s (retorno a la banda de ±1.5°) |

En una de las pruebas se mantuvo el brazo en equilibrio durante dos periodos de 57 s y 33 s, separados por una desactivación del control. De los cinco golpes manuales evaluados en otra prueba, tres fueron compensados directamente por el LQR y los otros dos requirieron la intervención del supervisor.

![Respuesta experimental con levantamiento desde ambos topes y balance](Resultados/Graficas/fig_res_corrida_completa.png)

El sistema cumplió cuatro de las seis especificaciones planteadas. La oscilación del brazo impidió que permaneciera dentro de la banda de ±0.5° exigida para el tiempo de establecimiento. El sobrepaso después del levantamiento fue de 3.5° a 4.3°, por encima de la meta de 1.5°. No se realizó una prueba física de sobrepaso bajo la condición inicial específica definida en el diseño (brazo a 3° y rueda detenida).

Las demás gráficas y el análisis detallado de las pruebas se encuentran en [Resultados/Graficas/](Resultados/Graficas/) y en el [informe final](Documentacion/).

## Organización del repositorio

| Carpeta | Contenido |
| --- | --- |
| [Controlador/](Controlador/) | Código del controlador implementado en el Arduino Nano. |
| [Diseno_Mecanico/](Diseno_Mecanico/) | Archivos CAD de las piezas, ensamblaje de la planta y planos mecánicos. |
| [Documentacion/](Documentacion/) | Informe final del proyecto. |
| [Electronica/](Electronica/) | Diagrama de conexiones y hojas de datos de los componentes utilizados. |
| [Imagenes/](Imagenes/) | Imágenes del diseño y de la planta construida. |
| [Resultados/](Resultados/) | Gráficas, registros experimentales y script de visualización de datos. |
| [Simulaciones_Simulink/](Simulaciones_Simulink/) | Modelos de simulación, scripts de MATLAB, parámetros de control y archivos STEP utilizados en Simscape. |

## Uso de los archivos

Para consultar o modificar la simulación, se requiere MATLAB con Simulink, Simscape, Simscape Multibody y Control System Toolbox. Desde la carpeta `Simulaciones_Simulink/`, ejecutar `inicio_control.m` para cargar los parámetros y luego abrir `Assembly1.slx`.

El programa que se ejecuta en la planta física es [pendulo_final.ino](Controlador/pendulo_final/pendulo_final.ino). Se puede abrir desde el Arduino IDE seleccionando la placa Arduino Nano.

El script [grafica_angulo.m](Resultados/Pruebas_experimentales/grafica_angulo.m) permite comparar en tiempo real el ángulo medido con el modelo simulado. Para utilizarlo, se debe configurar el puerto COM del Arduino en el script y cerrar el monitor serie del Arduino IDE. Al cerrar la gráfica se guarda el registro en `angulo_log.csv`, por lo que conviene conservar una copia del archivo experimental original antes de realizar una nueva prueba.

## Integrantes

- Allizon Castro Mesén
- Andrey Corella Chaves
- Leandro Rojas Arias
