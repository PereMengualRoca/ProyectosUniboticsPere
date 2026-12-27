[← Volver a la portada](../README.md)

# Rescue People: búsqueda y localización de náufragos con un dron

Solución al ejercicio [**Rescue People**](https://jderobot.github.io/RoboticsAcademy/exercises/Drones/rescue_people) de JdeRobot Robotics Academy (plataforma **Unibotics**). Un dron simulado en Gazebo despega de un barco, vuela hasta la zona donde se vio por última vez a los supervivientes, reconoce sus caras con la cámara ventral, guarda la posición de cada una y vuelve a aterrizar en el barco. Todo ello, en el menor tiempo posible.

La idea principal es **no buscar caras desde el principio**. Primero se sube a 28 m y se localiza todo lo que no es mar. Después se baja a 8 m y se pasa solo por esos puntos para confirmar que hay una cara.

| | En Unibotics (1 misión) | En el simulador de este proyecto (media de 5) |
|---|:---:|:---:|
| Personas localizadas | **6 de 6** | **6 de 6** |
| Duración, de despegue a aterrizaje | **154.1 s** de reloj, unos **49 s** de simulación | **43.5 s** de simulación |
| Error medio de posición | **13 cm** | **10 cm** |
| Detecciones falsas o repetidas | **0** | **0** |

En Unibotics la simulación iba a un 32 % de la velocidad real, y por eso el reloj marca unas tres veces más que el tiempo simulado ([detalle](#unibotics-frente-al-simulador)).

![Recorrido del dron y altura durante la misión](img/mision.png)

*Misión en el mundo oficial, registrada con el simulador de este proyecto. En azul claro, lo que se ve desde cada uno de los dos puntos de observación.*

---

## Índice

1. [Estructura del proyecto](#estructura-del-proyecto)
2. [Instrucciones de uso](#instrucciones-de-uso)
3. [Cómo funciona](#cómo-funciona)
4. [Parámetros](#parámetros)
5. [Ejemplo de ejecución](#ejemplo-de-ejecución)
6. [Rendimiento](#rendimiento)
7. [Análisis de los resultados](#análisis-de-los-resultados)
8. [Ajuste, limitaciones y mejoras](#ajuste-limitaciones-y-mejoras)
9. [Referencias](#referencias)

---

## Estructura del proyecto

```
.
├── README.md
├── .gitignore
├── rescue_people.py            # solución: es lo que se pega en Unibotics
├── img/                        # figuras y capturas de este README
├── simulador/
│   ├── simular.py              # ejecuta la solución sin Unibotics
│   └── evaluar.py              # batería de pruebas de rendimiento
└── resultados/
    └── pruebas.csv             # resultado de cada una de las pruebas
```

---

## Instrucciones de uso

### En Unibotics

**Requisitos:** acceso al ejercicio **Rescue People** en [Unibotics](https://unibotics.org) o una instalación local de Robotics Academy con Docker. No hay que instalar nada más: `HAL`, `WebGUI`, `Frequency`, OpenCV, NumPy y el clasificador Haar ya vienen en el entorno del ejercicio.

1. Abrir el ejercicio **Rescue People** y esperar a que cargue la simulación, con el dron sobre el barco.
2. Copiar el contenido completo de `rescue_people.py` en el editor.
3. Pulsar el botón de ejecución (▶). El dron despega solo y hace toda la misión.
4. Seguir la misión en la interfaz:
   - **Imagen de la cámara:** cada objeto detectado lleva un recuadro, amarillo si está pendiente, verde si se le ha confirmado la cara y rojo si se ha descartado.
   - **Mapa:** zona de búsqueda, parte ya vista (verde oscuro), recorrido, barco (blanco), dron (azul) y personas.
   - **Consola:** cada cambio de estado con su tiempo y, al final, el resumen con las coordenadas.
5. Antes de repetir la prueba, detener el código y **reiniciar la simulación**, para que el dron vuelva a salir del barco.

Los parámetros están agrupados al principio del fichero, en la sección `CONFIGURACION`.

### Sin Unibotics (simulador ligero)

`simulador/simular.py` ejecuta el mismo `rescue_people.py`, sin cambiarlo, contra una versión simulada de `HAL`. Sirve para repetir la misión muchas veces y medirla. Necesita Python 3, `opencv-python` y `numpy`, además de las texturas del repositorio oficial del ejercicio. Los comandos se ejecutan desde la carpeta de este proyecto, la que contiene `rescue_people.py`:

```bash
pip install opencv-python numpy

# Descarga solo las texturas y el clasificador, no todo el repositorio
git clone --depth 1 --filter=blob:none --sparse https://github.com/JdeRobot/RoboticsInfrastructure
git -C RoboticsInfrastructure sparse-checkout set CustomRobots/drone_assets/models/face{1..6} resources/exercises/rescue_people

# Una misión en el mundo oficial
python3 simulador/simular.py rescue_people.py --recursos RoboticsInfrastructure

# Un mundo aleatorio con 8 personas
python3 simulador/simular.py rescue_people.py --recursos RoboticsInfrastructure --aleatorio --n 8 --semilla 3

# Toda la batería de pruebas (tarda del orden de media hora)
python3 simulador/evaluar.py --recursos RoboticsInfrastructure
```

---

## Cómo funciona

```mermaid
stateDiagram-v2
    [*] --> DESPEGUE
    DESPEGUE --> BUSCAR: dron en el aire
    BUSCAR --> VERIFICAR: zona vista al 100 %
    VERIFICAR --> VOLVER: no quedan candidatos
    VERIFICAR --> BUSCAR: ninguna cara, probar el siguiente plan
    BUSCAR --> VOLVER: tiempo máximo o fallo de cámara
    VOLVER --> ATERRIZAR: centrado sobre el barco
    ATERRIZAR --> FIN
    FIN --> [*]
```

| Estado | Qué hace |
|---|---|
| **DESPEGUE** | Subida corta con `HAL.takeoff`. El resto de la altura se gana ya en ruta. |
| **BUSCAR** | Va a la zona mientras sube a 28 m y la observa entera. Anota los objetos que no son mar. |
| **VERIFICAR** | Baja a 8 m y pasa por cada candidato, en el orden más corto, hasta verle la cara. |
| **VOLVER** | Regresa bajando en diagonal hasta quedar centrado sobre el barco. |
| **ATERRIZAR / FIN** | `HAL.land` e informe final en la consola. |

En cada vuelta del bucle se lee el estado del dron, se procesa la imagen si es nueva y se envía una orden de velocidad:

```mermaid
flowchart LR
    A["Imagen nueva<br/>320x240"] --> B["1. Separar<br/>del mar"]
    B --> C["2. Buscar la cara<br/>en cada objeto"]
    C --> D["3. Píxel a<br/>metros"]
    D --> E["4. Actualizar<br/>candidatos"]
    E --> F["5. Elegir el<br/>siguiente punto"]
    F --> G["6. Perfil de<br/>velocidad"]
    G --> H["HAL.set_cmd_vel"]
    P["Posición, actitud<br/>y velocidad"] --> D
    P --> G
```

### Datos de partida

**De GPS a metros.** El enunciado da las posiciones en grados. Convertidas a UTM (zona 30N):

| | GPS | Este (m) | Norte (m) |
|---|---|:---:|:---:|
| Barco | 40º16'48.2" N, 3º49'03.5" W | 430492.16 | 4459162.06 |
| Supervivientes | 40º16'47.23" N, 3º49'01.78" W | 430532.50 | 4459131.78 |
| **Diferencia** | | **+40.34** | **−30.28** |

Los supervivientes están, por tanto, unos 40 m al este y 30 m al sur del barco. Como el punto es aproximado, se busca en un rectángulo de 36 × 28 m centrado en él.

**Ejes.** La documentación web indica que *x* apunta al norte e *y* al oeste. Sin embargo, en el código del ejercicio el dron aparece en el origen del mundo de Gazebo sin girar y su posición se publica en esos mismos ejes, donde *x* es el este e *y* el norte. Para no depender de cuál se use, el programa tiene **dos zonas** en `ZONAS`: si en la primera no confirma a nadie, prueba la segunda. En la prueba en Unibotics, las 6 personas aparecieron en la primera, la de los ejes de Gazebo.

**Cámara y dron.** Datos tomados de los modelos de Gazebo del repositorio oficial:

| Dato | Valor |
|---|---|
| Resolución de la cámara ventral | 320 × 240 px |
| Campo de visión horizontal | 1.02974 rad (59°) → distancia focal f ≈ 283 px |
| Velocidad máxima del dron | 5 m/s por eje |
| Aceleración máxima | 1 m/s² en cada eje horizontal, 2 m/s² en vertical |
| Tamaño de cada persona | plano de 1.5 × 3 m a ras de agua, con una cara de ~0.5 m |

A una altura *z*, la imagen cubre en el suelo:

```math
\text{ancho} = 2z\,\tan\frac{HFOV}{2} \approx 1.13\,z
\qquad
\text{alto} = \tfrac{3}{4}\,\text{ancho} \approx 0.85\,z
```

| Altura | Zona visible | Persona | Cara |
|:---:|:---:|:---:|:---:|
| 28 m | 31.7 × 23.8 m | 15 × 30 px | 5 px |
| 8 m | 9.1 × 6.8 m | 53 × 106 px | 18 px |
| 3 m | 3.4 × 2.5 m | 141 × 283 px | 47 px |

Esta tabla explica toda la estrategia. A 3 m las caras se ven muy bien, pero cada imagen cubre tan poco que hacen falta unas diez pasadas sobre toda la zona. A 28 m no se distingue ninguna cara, pero una persona entera sí se ve, y bastan **dos puntos de observación** para cubrir los 36 × 28 m.

### 1. Búsqueda desde arriba

- **Puntos de observación:** el número de filas y columnas se calcula con la zona visible, dejando un 10 % de solape. Se prueban los zigzags posibles (por filas o por columnas, desde cada esquina) y se elige el más rápido desde donde está el dron.
- **Rejilla de cobertura:** la zona se divide en celdas de 1 m². Con cada imagen se proyectan las esquinas de la cámara sobre el mar y se marcan las celdas que quedan dentro. Una celda cuenta como vista cuando ha aparecido en 2 imágenes.
- La búsqueda termina cuando la cobertura llega al 100 %. Si queda algún hueco, el dron va a él, y si un punto ya se ha visto de camino, se lo salta.

Gracias a la rejilla **no hace falta saber cuántas personas hay**: se sabe que no falta ninguna porque se ha mirado toda la zona.

### 2. Detección de objetos por color

![Pasos de la detección: imagen, máscara, candidatos y recorte de la cara](img/vision.png)

*Pasos 1 a 3: vista general a 28 m. Paso 4: recorte de una persona a 8 m, ya enderezado, con la detección de Haar en verde (la cara está pixelada solo para esta figura). Imágenes generadas con el simulador de este proyecto.*

1. Se estima el **color local del mar** con una mediana en una ventana de unos 5 m. Al ser local, los cambios suaves de tono del agua no molestan.
2. Se resta a la imagen y se marcan los píxeles que se alejan más de max(20, 5 · mediana de la diferencia). El umbral se adapta así al ruido de cada imagen.
3. Un cierre morfológico une la cabeza con el cuerpo.
4. Se agrupan los píxeles y se descartan los grupos que, **convertidos a metros**, no tienen tamaño de persona: menos de 0.3 m², más de 6 m² o más de 5 m de largo.

### 3. Confirmación de la cara

El clasificador Haar solo reconoce caras derechas, y aquí las personas flotan en cualquier dirección. Lo habitual es girar la imagen completa muchas veces y buscar en todas. En su lugar, se aprovecha que ya se sabe dónde está cada cuerpo:

1. Se calcula el **eje mayor** del cuerpo (primer vector propio de la covarianza de sus píxeles).
2. La cabeza está en uno de los dos extremos. Se recorta cada uno, se gira para ponerlo vertical y se amplía hasta que la cara mida unos 50 px.
3. Se pasa Haar por ese recorte de 150 × 150 px. Si no hay cara, se repite con ±15°.

Son como mucho 6 recortes pequeños, y casi siempre basta con uno o dos, porque se recuerda la orientación que funcionó en la imagen anterior. Como el recorte está centrado y derecho, se puede exigir mucha seguridad al clasificador (`minNeighbors` = 9) sin perder caras, y así se evitan los falsos positivos.

Una persona se da por **confirmada** cuando se le ve la cara en 3 imágenes distintas.

### 4. De píxeles a coordenadas

Cada píxel (u, v) define un rayo. Con la cámara mirando hacia abajo, la parte superior de la imagen hacia delante (+x) y la derecha hacia −y, el rayo en ejes del dron es:

```math
\mathbf{r} = \left(-\frac{v-c_y}{f},\; -\frac{u-c_x}{f},\; -1\right)
\qquad
\mathbf{r}_m = R(\text{roll},\text{pitch},\text{yaw})\,\mathbf{r}
```

y el punto del mar es la intersección de ese rayo con el plano z = 0:

```math
(X, Y) = (x_d, y_d) - \frac{z_d}{r_{m,z}}\,(r_{m,x},\, r_{m,y})
```

La **inclinación del dron no se puede ignorar**: al acelerar a 1 m/s² se inclina unos 6°, que a 28 m de altura son casi 3 m de error.

La posición final de cada cara es la **mediana de las 6 mejores observaciones**. Las mejores son las tomadas desde más abajo y más despacio.

### 5. Autocalibración del retardo de la cámara

La imagen llega con retraso respecto a la posición del dron. A 4.8 m/s, un retardo mal estimado en 0.2 s desplaza a las personas casi 1 m.

El programa guarda el historial de posiciones y calcula el retardo durante el vuelo con una idea sencilla: **las personas no se mueven**. Prueba retardos entre 0 y 1.4 s, vuelve a proyectar con cada uno las últimas observaciones y se queda con el que las deja más quietas:

```math
\tau^* = \arg\min_{\tau} \sum_{\text{objeto } i}\;\sum_{k} \left\| \mathbf{p}_{i,k}(\tau) - \mathrm{mediana}_k\,\mathbf{p}_{i,k}(\tau) \right\|_1
```

Solo se corrige cuando el mínimo es claro, es decir, después de acelerar, frenar o girar. A velocidad constante, un retardo equivocado desplaza todas las observaciones por igual y no se puede distinguir.

### 6. Seguimiento de candidatos

Cada detección se asocia al candidato más cercano. Si no hay ninguno cerca, se crea uno nuevo. Cada candidato puede acabar de estas formas:

| Resultado | Cuándo |
|---|---|
| **Confirmado** | Se le ha visto la cara en 3 imágenes |
| **Repetido** | Su cara está a menos de 1 m de otra ya confirmada: es la misma persona |
| **Descartado** | Se ha inspeccionado de cerca y no tiene cara (restos flotando) |
| **Fantasma** | El punto está a la vista y ahí solo hay mar: era un error de detección |

Un objeto visto desde arriba necesita al menos 5 detecciones para que el dron vaya a comprobarlo. Si no se le encuentra la cara a 8 m, el dron baja a 5.5 m y después a 3.8 m antes de descartarlo.

### 7. Orden de visita

Es el problema del viajante, con salida en el dron y llegada en el barco. Con 7 candidatos o menos se prueban **todas las permutaciones**. Con más, se parte del vecino más próximo y se mejora la ruta con 2-opt.

El coste no es la distancia, sino el **tiempo de vuelo**. Como cada eje tiene su propio límite, un tramo tarda lo que tarde el eje más lento:

```math
t(d) = \begin{cases} 2\sqrt{d/a} & \text{si } d < V^2/a \\[4pt] d/V + V/a & \text{en otro caso} \end{cases}
\qquad
t_{tramo} = \max\left(t(\Delta x),\, t(\Delta y),\, t(\Delta z)\right)
```

Además, no hace falta llegar encima de cada persona. Basta con que entre completa en la imagen, así que el dron apunta al **borde de la ventana de visión más próximo a la siguiente**.

### 8. Control de vuelo

Los tres ejes se controlan por separado con un perfil de velocidad que acelera, mantiene la máxima y frena a tiempo:

```math
v = \mathrm{signo}(e)\,\min\left(V_{max},\; K_P\,|e|,\; \sqrt{2\,a\,|e|}\right)
\qquad
e = x_{obj} - x - \dot x\, T_{ad}
```

- El término √(2a·|e|) es la velocidad desde la que aún se puede frenar en la distancia que queda.
- T<sub>ad</sub> (0.55 s) **adelanta la frenada** para compensar lo que tarda el dron en responder y no pasarse del objetivo.
- Si el punto siguiente queda en el mismo sentido, se pasa **sin frenar**.
- La velocidad se calcula en ejes del mundo y se convierte a los del dron con Rᵀ, porque `HAL.set_cmd_vel` trabaja en ejes del cuerpo.

Se usa `set_cmd_vel` y no `set_cmd_pos` porque esta última está limitada a 1 m/s dentro del propio HAL. Por el mismo motivo, el despegue con `HAL.takeoff` es muy corto y el resto de la subida se hace avanzando.

### 9. Seguridad y plan de emergencia

- **Si no se confirma a nadie**, se prueba la segunda zona. Si tampoco hay nadie, se recorre cada zona a 6 m con el **método clásico**: Haar en la imagen completa, girada cada 30°.
- **Sin telemetría**, el dron se queda quieto. **Sin imágenes nuevas** durante 5 s, se detiene; a los 20 s, vuelve al barco.
- **Tiempo máximo** de búsqueda de 600 s, tras el que regresa.
- **Nunca toca el agua:** por debajo de 2.5 m se ordena subir, salvo en la vuelta al barco.
- **Solo aterriza centrado** sobre la plataforma, que mide 0.9 m: a menos de 0.25 m del centro y casi parado.
- No se usa `HAL.get_landed_state()`, porque los valores que da el código actual no coinciden con los de la documentación.

---

## Parámetros

| Parámetro | Valor | Significado |
|---|:---:|---|
| `ZONAS` | 2 zonas | Centro y tamaño de cada zona de búsqueda, por orden de prueba |
| `PERSONAS_ESPERADAS` | `None` | Con un número, la búsqueda termina al encontrar a todas |
| `TIEMPO_MAX` | 600 s | Límite de tiempo antes de volver |
| `Z_VISTA` | 28 m | Altura de la vista general |
| `Z_CARA` | 8 m | Altura para confirmar caras |
| `Z_DUDA` | 5.5 y 3.8 m | Alturas si a 8 m no se confirma |
| `Z_BARRIDO` | 6 m | Altura del barrido de emergencia |
| `RETARDO` | 0.25 s | Retardo inicial de la cámara; se corrige en vuelo |
| `V_MAX` | 4.8 m/s | Velocidad máxima por eje |
| `ACEL` / `ACEL_Z` | 0.85 / 1.6 m/s² | Aceleración supuesta, algo menor que la real |
| `KP` | 1.0 s⁻¹ | Ganancia cerca del objetivo |
| `ADELANTO` | 0.55 s | Compensación del retraso del dron |
| `CARA_PX` | 50 px | Tamaño al que se amplía la cara antes de Haar |
| `VECINOS` | 9 | `minNeighbors` de Haar |
| `ACIERTOS` | 3 | Imágenes con cara para confirmar |

---

## Ejemplo de ejecución

### En Unibotics

Misión completa, con el dron saliendo del barco. En cada captura: el mapa, la cámara ventral con las detecciones, Gazebo y la consola.

| 1. Vista general (41 s) | 2. Las 6 caras confirmadas (103 s) |
|:---:|:---:|
| ![Unibotics: vista general de la zona](img/unibotics_buscar.png) | ![Unibotics: las seis personas confirmadas](img/unibotics_verificar.png) |
| A 27.8 m de altura ya hay 4 candidatos (amarillo). Zona cubierta: 38 %. | A 8.1 m, la última persona tiene el recuadro verde y el dron emprende la vuelta. |

| 3. Llegada al barco (146 s) | 4. Fin de la misión (154 s) |
|:---:|:---:|
| ![Unibotics: el dron sobre el barco](img/unibotics_volver.png) | ![Unibotics: dron aterrizado y resumen](img/unibotics_final.png) |
| El dron, centrado sobre la plataforma, a punto de aterrizar. | Dron aterrizado y resumen en la consola. |

Salida de la consola:

```
[   9.5 s] BUSCAR
  VISTA centrada en (40.3, -30.3)
[  63.4 s] VERIFICAR
  Persona 1 confirmada en (41.51, -39.11)
  Persona 2 confirmada en (40.07, -33.03)
  Persona 3 confirmada en (36.13, -35.24)
  Persona 4 confirmada en (37.93, -30.54)
  Persona 5 confirmada en (31.52, -39.67)
  Persona 6 confirmada en (24.05, -34.49)
[ 101.4 s] VOLVER
[ 146.1 s] ATERRIZAR
[ 154.1 s] FIN

=== RESUMEN: Busqueda completa ===
Tiempo total: 154.1 s | Personas: 6 | Cobertura de la zona: 100%
Vision: 831 imagenes, 10.6 ms de media | Retardo de camara estimado: 0.90 s
DESPEGUE 9.5 s | BUSCAR 53.9 s | VERIFICAR 38.0 s | VOLVER 44.7 s | ATERRIZAR 8.0 s
ID 1: X=24.05 Y=-34.49 m
ID 2: X=36.11 Y=-35.19 m
ID 3: X=31.53 Y=-39.66 m
ID 4: X=37.93 Y=-30.52 m
ID 5: X=40.09 Y=-33.04 m
ID 6: X=41.52 Y=-39.11 m
```

### En el simulador

Interfaz que genera el programa. A la izquierda, la cámara durante la vista general, con los candidatos recuadrados. A la derecha, el mapa al terminar, con las 6 personas en verde.

![Interfaz del programa: cámara y mapa](img/interfaz.png)

Salida de la consola en el mundo oficial:

```
[   2.3 s] BUSCAR
  VISTA centrada en (40.3, -30.3)
[  15.2 s] VERIFICAR
  Persona 1 confirmada en (41.57, -39.12)
  Persona 2 confirmada en (40.10, -33.06)
  Persona 3 confirmada en (37.88, -30.52)
  Persona 4 confirmada en (36.06, -35.08)
  Persona 5 confirmada en (31.50, -39.71)
  Persona 6 confirmada en (24.08, -34.52)
[  29.3 s] VOLVER
[  40.9 s] ATERRIZAR
[  43.2 s] FIN

=== RESUMEN: Busqueda completa ===
Tiempo total: 43.2 s | Personas: 6 | Cobertura de la zona: 100%
Vision: 387 imagenes, 2.8 ms de media | Retardo de camara estimado: 0.21 s
DESPEGUE 2.3 s | BUSCAR 13.0 s | VERIFICAR 14.1 s | VOLVER 11.6 s | ATERRIZAR 2.3 s
ID 1: X=24.08 Y=-34.52 m
ID 2: X=31.50 Y=-39.71 m
ID 3: X=36.05 Y=-35.07 m
ID 4: X=37.88 Y=-30.52 m
ID 5: X=40.10 Y=-33.08 m
ID 6: X=41.56 Y=-39.11 m
```

---

## Rendimiento

### Unibotics frente al simulador

**Posición de las personas en Unibotics.** La posición real es la de la cara de cada persona en el fichero del mundo oficial:

| ID | Medida (m) | Real (m) | Error |
|:---:|:---:|:---:|:---:|
| 1 | (24.05, −34.49) | (24.10, −34.56) | 8 cm |
| 2 | (36.11, −35.19) | (36.00, −35.00) | 22 cm |
| 3 | (31.53, −39.66) | (31.46, −39.84) | 19 cm |
| 4 | (37.93, −30.52) | (37.84, −30.46) | 11 cm |
| 5 | (40.09, −33.04) | (40.00, −33.00) | 10 cm |
| 6 | (41.52, −39.11) | (41.46, −39.16) | 8 cm |
| | | **Media** | **13 cm** |

**Tiempo.** Gazebo indica en su ventana a qué velocidad va la simulación. En las capturas de la misión marca entre un 30 y un 33 % del tiempo real (media, 32 %), porque depende de la potencia del ordenador. Los 154.1 s de reloj equivalen así a unos **49 s de simulación**. Para comparar, se ha repetido la misión 3 veces en el simulador de este proyecto a esa misma velocidad (`--rtf 0.316`):

| Fase | Unibotics (reloj) | Simulador (reloj) |
|---|:---:|:---:|
| DESPEGUE | 9.5 s | 6.9 s |
| BUSCAR | 53.9 s | 41.3 s |
| VERIFICAR | 38.0 s | 43.9 s |
| VOLVER | 44.7 s | 38.4 s |
| ATERRIZAR | 8.0 s | 7.7 s |
| **Total** | **154.1 s** | **138.3 s** |

La misión real duró un 11 % más de lo previsto por el simulador. Es una diferencia pequeña, así que las pruebas siguientes sirven para comparar unas variantes con otras, aunque el tiempo exacto en Unibotics cambie.

### Cómo se han hecho las demás pruebas

El resto de cifras de esta sección se han obtenido con el **simulador de este proyecto, no con Unibotics**. En Unibotics el mundo es siempre el mismo y cada prueba hay que lanzarla a mano. Con el simulador se han podido hacer 163 misiones, también con personas en otras posiciones y con distintos retardos, velocidades de cámara y colores.

El simulador usa los datos reales de la cámara, el dron, el mundo y las texturas del ejercicio, y tiene en cuenta lo que tarda el programa en calcular. Aun así es una **simplificación**: el mar es sintético y la física del dron, aproximada. Los tiempos que siguen son **de simulación**, no de reloj. El resultado de cada prueba está en [`resultados/pruebas.csv`](resultados/pruebas.csv).

### Resultados en el simulador

| Prueba | Misiones | Personas | Falsas | Tiempo medio (mín.–máx.) | Error medio |
|---|:---:|:---:|:---:|:---:|:---:|
| **Mundo oficial** | 5 | 30 de 30 | 0 | 43.5 s (43.2–43.8) | 10 cm |
| **Mundos aleatorios** | 30 | 158 de 158 | 0 | 53.1 s (37.4–70.5) | 9 cm |
| Ejes de la documentación web (segunda zona) | 1 | 6 de 6 | 0 | 81.3 s | 7 cm |
| Simulación lenta, cámara a 6 imágenes/s y colores apagados | 1 | 6 de 6 | 0 | 51.2 s | 9 cm |
| Mundo oficial con 6 objetos flotantes sin cara | 1 | 6 de 6 | 0 | 73.2 s | 10 cm |
| Nadie en el mar | 1 | – | 0 | 317.8 s | – |

En los mundos aleatorios cambian a la vez el número de personas (3 a 8), sus posiciones, el retardo de la cámara (0.05 a 0.45 s), las imágenes por segundo (8 a 25), la frecuencia de la telemetría (5 a 20 Hz), el color de las personas y la velocidad de la simulación (de 0.5 a 1 veces el tiempo real).

### En qué se va el tiempo

Misión en el mundo oficial, en el simulador:

| Fase | Tiempo | Parte del total | Qué incluye |
|---|:---:|:---:|---|
| DESPEGUE | 2.3 s | 5 % | Subida corta sobre el barco |
| BUSCAR | 13.0 s | 30 % | Ida, subida a 28 m y vista completa de la zona |
| VERIFICAR | 14.1 s | 33 % | Bajada a 8 m y confirmación de las 6 caras |
| VOLVER | 11.6 s | 27 % | Vuelta al barco, bajando |
| ATERRIZAR | 2.3 s | 5 % | Descenso final con `HAL.land` |
| **Total** | **43.3 s** | | |

Solo ir hasta el punto GPS, parar y volver ya cuesta unos 28 s con los límites de velocidad y aceleración usados. Sumando el despegue y el aterrizaje son unos **33 s**, de modo que buscar en toda la zona y verificar las 6 caras añade solo unos **10 s**.

### Cuánto aporta cada decisión

Se ha repetido la misión en los mismos 10 mundos aleatorios cambiando **una sola cosa** del programa cada vez:

![Tiempo medio de misión según la variante](img/aportacion.png)

| Variante | Tiempo medio | Diferencia | Personas |
|---|:---:|:---:|:---:|
| **Programa completo** | **53.7 s** | – | 55 de 55 |
| Ir al centro de cada persona, en vez de al borde de la ventana de visión | 57.7 s | +4.0 s (+7 %) | 55 de 55 |
| Limitar la velocidad a 3 m/s | 60.9 s | +7.2 s (+13 %) | 55 de 55 |
| Verificar las caras a 4 m, en vez de a 8 m | 61.0 s | +7.3 s (+14 %) | 54 de 55 |
| Visitar en el orden de detección, sin optimizar | 62.7 s | +9.0 s (+17 %) | 55 de 55 |
| Vista general a 15 m, en vez de a 28 m | 64.7 s | +11.0 s (+21 %) | 55 de 55 |
| Subir del todo antes de avanzar | 79.5 s | +25.8 s (+48 %) | 55 de 55 |
| Barrido clásico a 6 m con Haar, sin vista general | 130.7 s | +77.1 s (+144 %) | 55 de 55 |

---

## Análisis de los resultados

**1. La altura es la decisión que más pesa.** El barrido clásico tarda 2.4 veces más que el programa completo, aunque también encuentra a todas las personas. A 6 m cada imagen cubre 6.8 × 5.1 m, así que hay que recorrer la zona en varias pasadas y despacio. A 28 m se ve entera desde dos puntos que, además, quedan casi en la línea de ida. Por eso la búsqueda apenas añade tiempo al viaje.

**2. Subir y avanzar a la vez ahorra unos 26 s.** `HAL.takeoff` sube a 1 m/s, y llegar así a 28 m cuesta más de 25 s parado sobre el barco. Haciéndolo en ruta, la subida sale gratis, porque el dron ya está arriba cuando llega a la zona.

**3. La velocidad máxima importa menos de lo que parece.** Reducir la velocidad de 4.8 a 3 m/s (un 38 % menos) solo alarga la misión un 13 %. Con 0.85 m/s² hacen falta casi 14 m para alcanzar los 4.8 m/s, y las personas están más cerca entre sí. En distancias cortas, lo que cuenta es **no frenar**: de ahí el paso por los puntos sin parar, la ventana de visión y el orden de visita.

**4. Verificar desde más abajo no resultó más seguro.** A 4 m la cara se ve más grande, pero la imagen cubre menos: el dron tarda un 14 % más y en las pruebas se dejó a una persona (54 de 55). A 8 m, el recorte ampliado y enderezado es suficiente para Haar.

**5. Buscar la cara solo donde hay un cuerpo hace posible volar rápido.** En el equipo de pruebas, el programa tarda una media de 2.8 ms por imagen, frente a unos 160 ms de Haar sobre la imagen completa en 12 giros. A 4.8 m/s, en 160 ms el dron avanza casi 0.8 m sin recibir órdenes nuevas. En 2.8 ms, poco más de 1 cm. En Unibotics, con el ordenador ocupado también en simular, la media fue de 10.6 ms.

**6. La autocalibración del retardo es lo que da precisión.** Se han repetido los 10 mundos aleatorios con un retardo real de 0.45 s, partiendo de una estimación inicial de 0.25 s:

| | Error medio | Error máximo | Personas | Falsas o repetidas |
|---|:---:|:---:|:---:|:---:|
| Con autocalibración | **9 cm** | 18 cm | 55 de 55 | 0 |
| Sin autocalibración | 51 cm | 96 cm | 54 de 55 | 2 |

En Unibotics se vio lo necesaria que es: el retardo estimado fue de **0.90 s** de reloj, muy lejos de los 0.25 s iniciales, porque la simulación iba lenta. Sin corregirlo, el error habría llegado a casi 1 m en los tramos rápidos. Con la corrección fue de 13 cm de media.

**7. Robustez.** En los mundos aleatorios del simulador se localizaron las 158 personas sin ninguna detección falsa, pese a cambiar a la vez el retardo, la frecuencia de las imágenes y los colores. El peor caso es no encontrar a nadie: el dron prueba las dos zonas con los dos métodos y tarda 5.3 minutos en darse por vencido. Los objetos sin cara no producen errores, pero sí retraso: 6 objetos añaden unos 30 s.

> **Conclusión:** la mejora no viene de volar más deprisa, sino de **mirar mejor**. Separar el problema en dos (primero *dónde hay algo* y después *si es una persona*) permite resolver cada parte a la altura que le conviene, y deja la misión a unos 10 s de lo que cuesta simplemente ir y volver.

---

## Ajuste, limitaciones y mejoras

### Guía rápida de ajuste

| Síntoma | Qué cambiar |
|---|---|
| Busca primero en la zona equivocada | Invertir el orden de `ZONAS` |
| Se deja objetos sin detectar desde arriba | Bajar `Z_VISTA` (con menos de ~27.5 m hacen falta más puntos de observación) |
| Baja a 5.5 m con frecuencia para confirmar | Bajar `Z_CARA` a 6 o 7 m |
| Confirma algo que no es una cara | Subir `VECINOS` o `ACIERTOS` |
| Se pasa de largo y retrocede | Subir `ADELANTO` o bajar `ACEL` |
| Tarda en centrarse sobre el barco | Subir `ADELANTO` |

### Limitaciones

- Dos personas a menos de 1 m se contarían como una, y si sus cuerpos se tocan se verían como un único objeto.
- Los objetos flotantes sin cara no se confunden con personas, pero cuestan tiempo, porque hay que acercarse a comprobarlos.
- La detección desde arriba depende de que las personas contrasten con el mar. Si no contrastan, queda el barrido clásico, que es mucho más lento.
- Se supone que las personas no se desplazan durante la misión.

### Posibles mejoras

- **Verificar de camino:** empezar a bajar hacia los primeros candidatos sin esperar a haber visto toda la zona.
- **Ruta continua:** optimizar la trayectoria completa por las ventanas de visión, en lugar de elegir primero el orden y después el punto de paso.
- **Detector de caras más moderno** (por ejemplo, YuNet, incluido en OpenCV), que permitiría confirmar desde más altura.
- **Cámara frontal:** ahora no se usa y podría detectar candidatos antes de llegar a la zona.

---

## Referencias

- JdeRobot Robotics Academy, [ejercicio Rescue People](https://jderobot.github.io/RoboticsAcademy/exercises/Drones/rescue_people).
- JdeRobot, [RoboticsInfrastructure](https://github.com/JdeRobot/RoboticsInfrastructure): mundo, modelo del dron, texturas y HAL.
- OpenCV, [Face Detection using Haar Cascades](https://docs.opencv.org/4.5.5/d2/d99/tutorial_js_face_detection.html).
- P. Viola y M. Jones, *Rapid Object Detection using a Boosted Cascade of Simple Features*, CVPR 2001.
