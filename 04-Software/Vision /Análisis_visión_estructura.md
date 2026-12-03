# Arquitectura de visión LARC Open 2026

Análisis del código de visión del robot 2026 para tomarlo como base en 2027. Revisado hasta el 2 de diciembre de 2026 sobre el repo [RoBorregos/LARC_OPEN_2026](https://github.com/RoBorregos/LARC_OPEN_2026), branch `main` (último merge: PR #30, `vision-merge-&-KNN`, 28 oct 2026), más el resto de las branches.

El código de visión está en `vision_orin/` y la parte de la Teensy que recibe los comandos está en `lib/Vision/`.

## Hardware

- Jetson Orin: corre toda la visión en Python. Usuario `orin`, repo en `/home/orin/LARC_OPEN_2026`, entorno con CUDA en `vision_orin/.venv-model`.
- Teensy 4.1: mueve los servos por un PCA9685. Se conecta a la Orin por USB serial a 115200.
- Cámaras, definidas en `vision_orin/cameras.json` y abiertas por VID:PID/serial con `link/camera_select.py` (así no importa el orden de `/dev/videoN` al arrancar):

| Rol | Cámara | ID USB | Formato |
|---|---|---|---|
| intake | ZED 2 (como cámara UVC, sin SDK) | 2b03:f780 | YUYV 1344x376 @ 15 fps |
| separator | Logitech C920 | 046d:08e5 | MJPG 640x480 @ 30 fps |
| benefits | Logitech C920 | 046d:0892, serial 0E9612EF | MJPG 640x480 @ 30 fps |

Las tres cámaras están en el mismo hub USB 2.0. Con YUYV en las C920 el bus se saturaba (menos de 1 fps), por eso las C920 se configuraron en MJPG. La ZED solo ofrece YUYV. En `vision_side_quest_xpgm/*.log` hay una grabación de 180 s que dio 11.3 fps y terminó con la cámara desconectada (`VIDIOC_REQBUFS: No such device`).

## Flujo general

```mermaid
flowchart TD
    ZED[ZED 2 - intake] --> I[intake script]
    C1[C920 - separator] --> S[separator script]
    C2[C920 - benefits] --> B[benefits.py]
    I -- "stdout VISION:XX" --> D[dispatcher.py]
    S -- "stdout VISION:FD:WW:CC" --> D
    B -- "stdout VISION:FE:XX" --> D
    D --> L[teensy_link.py<br/>trama 8 bytes, 50 Hz]
    L -- USB serial --> V[VisionLink<br/>Teensy]
    V --> SV[servos: 2 intake, separador, 2 puertas]
    SM[máquina de estados<br/>Teensy] -- "A0/A1/A2/A3" --> D
    V --- SM
```

`dispatcher.py` corre como servicio systemd (`vision_orin/service/larc-dispatcher.service`, a través de `tools/run_vision.py`). La Teensy pide la fase (beans o benefits) y el dispatcher lanza los scripts que le corresponden como subprocesos. Lee de cada uno las líneas `VISION:...` que imprime en stdout y arma el comando. La Orin no mueve ningún servo: solo manda el estado que quiere, y la Teensy decide cuándo aplicarlo.

## Qué corre en cada rol

En `dispatcher.py` hay cuatro banderas que deciden qué script corre: `USE_XPGM_TEST`, `VISION_MODE` (`model`, `knn` o `autocalib`), `GREEN_LIFT_MODE` y `SEPARATOR_AUTOCALIB`. En `main` están así: `USE_XPGM_TEST = True`, `VISION_MODE = "model"` y `GREEN_LIFT_MODE = True`. Como `USE_XPGM_TEST` está en True, las otras dos se ignoran para intake y separator.

| Rol | Lo que corre en main | Alternativa OpenCV | Alternativa con modelo |
|---|---|---|---|
| intake | `xpgm-testVision/intake-bridge-xpgm.py` | `main_vision/orin_vision.py` | `main_vision/orin_vision_model.py` |
| separator | `xpgm-testVision/separator-bridge-xpgm.py` | `separator/separator_vision.py` | `separator/separator_model.py` |
| benefits | `benefits/benefits.py` | - | - |

### Intake

Responde si hay que bajar el intake de arriba o el de abajo. Formato de salida: `VISION:XX`, donde el bit 0 es el intake superior y el bit 1 el inferior.

- xpgm (lo que corre ahora): cada ojo de la ZED es una zona; la ZED está montada en vertical, así que cada mitad se rota -90°. Primero busca círculos con `HoughCircles` (radio de 40 a 160 px) y los valida por soporte de borde. Si no encuentra ninguno, busca por máscaras HSV. El color se calcula con la mediana de H/S/V de los últimos 5 cuadros. Si la pelota es verde, nunca se baja. Cualquier otro color dentro de la compuerta (x 0.38–0.98, y ±0.18) baja el intake y lo mantiene 0.5 s.
- `orin_vision.py`: arma una máscara HSV (saturación alta o pixel oscuro, quitando la banda verde del fondo), aplica apertura y cierre, filtra contornos por área, radio y circularidad, y revisa si cruzan una banda fija. No distingue colores. Tiene autocalibración en un hilo aparte (`intake_autocalib.py` + `link/autocalib.py`), con ajustes acotados alrededor de una semilla. El filtro de Kalman está en el código pero desactivado (`GHOST_FRAMES = 0`).
- Modelo: YOLO11 (`model_runtime/core.py`) sobre el cuadro completo de 1344x376, con `imgsz` 640, conf 0.5 y GPU. Usa las mismas ROIs de `orin_config.json`. Con `GREEN_LIFT_MODE` la lógica se invierte: el intake se queda abajo y solo sube cuando ve una pelota verde. En modo `knn`, un modelo de una sola clase encuentra la pelota y el color lo decide un KNN (K=15) en CIELAB contra `models/curated_cloud.json` (24 000 puntos).

### Separator

Responde si la pelota va a la izquierda (madura) o a la derecha (sobremadura). Formato de salida: `VISION:FD:WW:CC`. El dispatcher solo cambia de lado cuando 3 cuadros seguidos coinciden, y mantiene el lado 100 ms.

- OpenCV (`separator_vision.py` y su copia en el bridge xpgm): ROI fija de 305x79 en (167, 267). Calcula el porcentaje de la ROI que cae en cada máscara HSV: warm, green, cool+negro y white. Con 60 % o más de blanco no hay pelota. Verde o warm va a la izquierda; cool o negro, a la derecha.
- Modelo: usa las clases YOLO dentro de la ROI. Negro y verde van a la izquierda, y después aplica `separator_mature_classes` y `separator_overmature_classes` de `model_config.json`.

### Benefits

`benefits.py` revisa tres ROIs de 16x16 (izquierda, centro, derecha) con HSV para rojo y azul. Solo reporta la caja (`VISION:FE:01` rojo, `02` azul) cuando las tres ROIs ven el mismo color, es decir, cuando el robot está centrado.

## Protocolo Orin → Teensy

Está implementado en `vision_orin/link/vision_protocol.py` y del lado C++ en `lib/Vision/VisionProtocol.*`, que deben mantenerse iguales. Es una trama de 8 bytes que se manda a 50 Hz:

```
AA 55 | VER=02 | SEQ | PHASE | PAYLOAD | STATUS | CRC8 (poly 0x07, bytes 2-6)
```

- PHASE: 0 IDLE, 1 BEANS, 2 BENEFITS, 3 HALT.
- PAYLOAD en BEANS: bit0 intake superior, bit1 intake inferior, bits 2-3 separador (0 neutral, 1 izquierda, 2 derecha).
- PAYLOAD en BENEFITS: bit0 puerta 1, bit1 puerta 2, bit2 caja visible.
- STATUS: fallas (intake y cámara son críticas), beans/benefits corriendo, Orin lista.
- De regreso, la Teensy manda bytes sueltos: `A0` start beans, `A1` stop, `A2` status, `A3` start benefits.

En la Teensy (`lib/Vision/VisionLink.cpp`), IDLE y HALT se aplican de inmediato. Cualquier otro comando necesita llegar igual 2 veces seguidas (`REQUIRED_CONFIRMATION_FRAMES` en `include/constants.h`). Si pasan 500 ms sin una trama válida, todo vuelve a estado seguro. `BeansState` detiene el robot mientras la Orin no reporte beans corriendo.

## Modelos

Los pesos están en `vision_orin/models/` y todos son YOLO11 (Ultralytics 8.4). Las métricas vienen de los metadatos de cada `.pt` y son sobre su propio set de validación; no hay medición en el robot.

| Archivo | Base | Tarea | Clases | mAP50-95 (caja) |
|---|---|---|---|---|
| `single_class_box_V1.pt` | yolo11s | detect | 1 | 0.887 |
| `single_class_seg_V1.pt` | yolo11s-seg | segment | 1 | 0.884 |
| `boxes_V1.pt` | yolo11s | detect | 6 colores | 0.863 |
| `boxes_V3.pt` | yolo11s | detect | 6 colores | 0.856 |
| `seg_V4.pt` | yolo11s-seg (imgsz 1280) | segment | 5 colores | 0.825 |
| `model_v3.pt` | yolo11n-seg | segment | 5 colores | 0.803 |

El dataset se capturó con `tools/record_dataset.py`, pero no está en el repo porque `vision_orin/dataset/` está en `.gitignore`.

## Branches

| Branch | Estado respecto a main | Contenido de visión |
|---|---|---|
| `add-treesAgain` | main + 5 commits (5 nov) | sin cambios de visión |
| `vision-fixes-&-testing` | igual a main | - |
| `cleanup` | 31 commits propios, 58 atrás | `boxes_V2.pt`, `seg_V3.pt`, `separator_debug.py`, benefits con 6 puntos |
| `vision-update` | 11 propios, 46 atrás | versión "que corre en la Orin" antes del merge |
| `xpgm-Vision` | 1 propio | origen de `xpgm-testVision/` |
| `dev-vision` | historia aparte | primera versión en la Orin, protocolo v2, `model_v3.pt` |
| `visionRaspPi`, `test_control` | historia aparte | versión anterior en Raspberry Pi (`Vision/Raspi_visao.py`), la Pi movía los servos, protocolo v5 |

Las demás (`priorityBool`, `servos-Start`, `movement-LookForLine`, `econders-Implementation`, `vision-integration`, `dev-RTOS`) no tienen cambios de visión relevantes.

## Dependencias

No hay `requirements.txt`. Según los imports se necesita: OpenCV con backend V4L2, numpy, pyserial, torch + torchvision con CUDA y ultralytics. Para los dashboards de `xpgm-testVision/` también se necesita matplotlib con TkAgg. Las herramientas web (`tools/tune_beans_web.py`, `tools/model_preview_web.py`, `tools/record_dataset.py`) usan `http.server` de la librería estándar.

## Problemas encontrados

1. `USE_XPGM_TEST = True` en `main`, aunque el comentario dice que el default debería ser False. En la práctica corre el código de prueba y no los scripts de producción.
2. `model_config.json` apunta a `models/boxes_V2.pt`, que no existe en `main` (solo en `cleanup`). Si se apaga `USE_XPGM_TEST`, el modo modelo falla al arrancar.
3. Los criterios de color no coinciden entre implementaciones. En OpenCV, azul y negro van a la derecha; en el modelo, `separator_mature_classes` manda azul y negro a la izquierda.
4. Hay código duplicado entre `xpgm-testVision/`, `vision_side_quest_xpgm/` y los scripts de producción, y los cambios en uno no llegan a los otros.
5. El debug de la Teensy y el protocolo comparten el mismo `Serial`. `teensy_link.py` toma como comando cualquier byte entre 0xA0 y 0xA3, y en UTF-8 algunos caracteres generan esos bytes (por ejemplo "á" = C3 A1 = STOP). Hoy ningún print los usa, pero sería fácil meter uno sin querer.
6. El mapeo de puertas de benefits está invertido en dos lados: en `dispatcher.py` y con `kSwapBenefitDoors` en `include/constants.h`.
7. `benefits.py` nunca manda el campo de caja visible, aunque el dispatcher y la Teensy ya lo soportan.
8. No están `lib/Vision/PROTOCOL.md` ni `test/vision/protocol_selftest.py`, que se mencionan en el código. Tampoco están las semillas de calibración, el dataset ni un README.
9. Hay código muerto: `lib/Vision/Vision.*` (protocolo v5), las llaves legacy en `separator_config.json` y `lib/systems/Seeds_Vision.py`.

## Siguientes pasos propuestos

- Grabar un set de prueba en la cancha y comparar ahí ek flujo actual, OpenCV con autocalibración y YOLO11 antes de entrenar algo nuevo (por ejemplo YOLOv8n). La comparación debería medir aciertos y latencia.
- Dejar los criterios de color en un solo archivo de configuración.
- Cuidar el almacenamiento de imágenes "basura".
- Cambiar la posición de la ZED para control de posición.

- 
## Glosario

| Término | Significado |
|---|---|
| autocalibración | Ajuste automático de umbrales HSV según la iluminación, acotado alrededor de una semilla (`link/autocalib.py`). |
| beans / benefits | Las dos fases de visión: recolectar y separar pelotas / depositarlas en las cajas roja y azul. |
| bridge xpgm | Scripts de `xpgm-testVision/` que adaptan el detector experimental al formato que espera el dispatcher. |
| contorno | Borde de una región blanca en una máscara binaria (`cv2.findContours`). |
| CRC8 | Byte de verificación al final de la trama; si no coincide, la Teensy descarta la trama. |
| cuadro (frame) | Una imagen individual capturada por la cámara. |
| detect / segment | Tipos de modelo YOLO: caja delimitadora / máscara por píxel de cada objeto. |
| dispatcher | Proceso principal en la Orin que lanza los scripts por fase y manda los comandos a la Teensy (`dispatcher/dispatcher.py`). |
| fps | Cuadros por segundo que entrega la cámara o que procesa un script. |
| Hough | Transformada que detecta círculos a partir de bordes (`cv2.HoughCircles`). |
| HSV | Espacio de color con tono (H), saturación (S) y brillo (V); en OpenCV H va de 0 a 179. |
| imgsz | Tamaño al que YOLO reescala la imagen antes de inferir. |
| intake / separator | Mecanismo que recoge pelotas / compuerta que las manda a izquierda o derecha. |
| KNN | Clasificación por los K vecinos más cercanos; aquí decide el color en CIELAB. |
| mAP50, mAP50-95 | Métrica de precisión de detección; promedio de AP con IoU de 0.5, o de 0.5 a 0.95. |
| máscara | Imagen binaria donde los píxeles que cumplen un rango de color quedan en blanco. |
| morfología | Operaciones de apertura y cierre para limpiar ruido en una máscara. |
| MJPG / YUYV | Formatos de video USB: comprimido / sin comprimir. |
| PCA9685 | Driver PWM por I2C que controla los servos desde la Teensy. |
| ROI | Región de interés: zona de la imagen que se analiza. |
| trama | Paquete de 8 bytes del protocolo v2 que la Orin manda a la Teensy. |
| UVC | Estándar de cámaras USB; la ZED se usa así, sin su SDK. |
| VID:PID | Identificadores de fabricante y producto USB usados para reconocer cada cámara. |
| watchdog | Temporizador en la Teensy que pone todo en estado seguro si no llega una trama en 500 ms. |
| YOLO11 / YOLOv8 | Generaciones de modelos de detección de Ultralytics; los sufijos n y s indican tamaño (nano, small). |
