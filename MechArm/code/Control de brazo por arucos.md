# MechArm270 · Control por Marcadores ArUco

Sistema de visión artificial que controla un brazo robótico **MechArm270** (Elephant Robotics) usando marcadores **ArUco** detectados con una cámara CSI (Jetson Nano/Xavier + GStreamer). El brazo alterna entre dos rutinas —**tomar** y **dejar**— según el marcador que detecte y su posición respecto a la cámara.

![Python](https://img.shields.io/badge/Python-3.8%2B-blue)
![OpenCV](https://img.shields.io/badge/OpenCV-ArUco-green)
![Platform](https://img.shields.io/badge/Platform-Jetson%20CSI-brightgreen)

---

## 📋 Tabla de contenidos

- [Descripción](#descripción)
- [Cómo funciona](#cómo-funciona)
- [Requisitos](#requisitos)
- [Instalación](#instalación)
- [Calibración de la cámara](#calibración-de-la-cámara)
- [Configuración](#configuración)
- [Uso](#uso)
- [Estructura del código](#estructura-del-código)
- [Ajustes según tu hardware](#ajustes-según-tu-hardware)
- [Roadmap / mejoras pendientes](#roadmap--mejoras-pendientes)
- [Licencia](#licencia)

---

## Descripción

El script implementa una **máquina de estados de dos fases**:

1. **`ESPERANDO_TOMAR`** — el sistema espera el marcador ArUco `ID 0` centrado y a `20 cm ± 0.5 cm` de la cámara. Al cumplirse, ejecuta la rutina de agarre y pasa al siguiente estado.
2. **`ESPERANDO_DEJAR`** — espera el marcador ArUco `ID 1` en las mismas condiciones para ejecutar la rutina de entrega, y vuelve al estado inicial.

El ciclo se repite indefinidamente mientras el programa esté en ejecución.

## Cómo funciona

```
┌─────────────────────────┐   ArUco 0 centrado    ┌─────────────────────────┐
│   ESPERANDO_TOMAR (ID 0) │ ────────────────────▶ │  rutina_agarrar()       │
└─────────────────────────┘   dentro de tolerancia └───────────┬─────────────┘
                                                                 ▼
┌─────────────────────────┐   ArUco 1 centrado    ┌─────────────────────────┐
│  ESPERANDO_DEJAR (ID 1) │ ◀──────────────────── │  cambia de estado       │
└─────────────────────────┘   dentro de tolerancia └─────────────────────────┘
              │
              ▼
      rutina_soltar() → vuelve a ESPERANDO_TOMAR
```

La posición del marcador se estima con `cv2.aruco.estimatePoseSingleMarkers`, convirtiendo la traslación (`tvec`) de metros a centímetros para evaluar si está dentro de la ventana de tolerancia en X, Y y Z.

## Requisitos

- Placa con soporte CSI + GStreamer (probado en NVIDIA Jetson)
- Brazo robótico **MechArm270** conectado por puerto serie
- Marcadores ArUco impresos del diccionario `DICT_6X6_250`, IDs `0` y `1`, de **15 cm** de lado
- Python 3.8+

### Dependencias de Python

```
opencv-contrib-python
numpy
pymycobot
```

## Instalación

```bash
git clone https://github.com/tu-usuario/tu-repo.git
cd tu-repo

python3 -m venv venv
source venv/bin/activate

pip install opencv-contrib-python numpy pymycobot
```

> `opencv-contrib-python` es necesario (no `opencv-python`) porque incluye el módulo `cv2.aruco`.

## Calibración de la cámara

El script requiere un archivo `calibracion_camara.npz` con las claves:

| Clave | Descripción |
|---|---|
| `camera_matrix` | Matriz intrínseca 3x3 de la cámara |
| `dist_coeffs` | Coeficientes de distorsión |
| `image_width`, `image_height` | Resolución usada durante la calibración |

Genera este archivo previamente con un patrón de tablero de ajedrez (chessboard) y `cv2.calibrateCamera`. Colócalo en la raíz del proyecto o actualiza la constante `CALIBRATION_FILE`.

## Configuración

Todos los parámetros ajustables están al inicio del script:

```python
CALIBRATION_FILE = "calibracion_camara.npz"
MARKER_LENGTH_M  = 0.15   # Lado del marcador ArUco en metros

TOLERANCIA_XY = 0.5   # cm, tolerancia en X/Y respecto al centro óptico
OBJETIVO_Z    = 20.0  # cm, distancia objetivo en Z
TOLERANCIA_Z  = 0.5   # cm, tolerancia en Z
```

| Variable | Significado |
|---|---|
| `MARKER_LENGTH_M` | Debe coincidir exactamente con el tamaño físico del marcador impreso |
| `TOLERANCIA_XY` | Margen de error aceptado en el plano horizontal/vertical |
| `OBJETIVO_Z` / `TOLERANCIA_Z` | Distancia focal objetivo y su margen de error |

## Uso

```bash
python3 control_mecharm_aruco.py
```

- El puerto serie del brazo está fijado a `/dev/ttyACM0` a `115200` baudios — ajústalo si tu sistema lo expone en otra ruta (p. ej. `/dev/ttyUSB0`).
- Se abrirá una ventana con el feed de la cámara, el estado actual y las coordenadas (X, Y, Z) de cada marcador detectado.
- Presiona **`ESC`** o **`q`** para salir.

### Colores en pantalla

| Color | Significado |
|---|---|
| 🟩 Verde | Marcador correcto y en posición → ejecutando rutina |
| 🟥 Rojo | Marcador correcto pero fuera de tolerancia → "ALINEAR EN CENTRO" |
| ⬜ Gris | Marcador detectado pero no corresponde al estado actual → "FUERA DE SECUENCIA" |

## Estructura del código

```
control_mecharm_aruco.py
├── Parámetros y calibración         # Constantes globales
├── rutina_agarrar(mc)                # Secuencia de movimientos para tomar el objeto
├── rutina_soltar(mc)                  # Secuencia de movimientos para dejar el objeto
├── gstreamer_pipeline(...)            # Construye el pipeline de captura CSI
├── load_calibration(filename)         # Carga camera_matrix / dist_coeffs desde .npz
├── scale_camera_matrix(...)           # Reescala la matriz intrínseca según resolución
├── create_aruco_parameters()          # Compatibilidad entre versiones de OpenCV
└── main()                              # Bucle de captura + detección + máquina de estados
```

## Ajustes según tu hardware

Antes de ejecutar en un entorno nuevo, revisa:

- [ ] **Puerto serie** del brazo (`/dev/ttyACM0`)
- [ ] **Archivo de calibración** correspondiente a tu cámara física
- [ ] **Tamaño real** del marcador ArUco impreso (`MARKER_LENGTH_M`)
- [ ] **Ángulos articulares** en `rutina_agarrar` / `rutina_soltar` (dependen de la disposición física de tu celda de trabajo)
- [ ] **IDs de los marcadores**: `0` = punto de recogida, `1` = punto de entrega

## Roadmap / mejoras pendientes

- [ ] Manejo de excepciones en las llamadas seriales al brazo (`send_angles`, `set_gripper_state`)
- [ ] Reemplazar `time.sleep` fijo por confirmación real de fin de movimiento
- [ ] Externalizar ángulos/tiempos a un archivo de configuración (YAML/JSON)
- [ ] Suavizado temporal (promedio de varios frames) para evitar falsos disparos por detecciones inestables

## Licencia

Especifica aquí la licencia del proyecto (por ejemplo, MIT).
