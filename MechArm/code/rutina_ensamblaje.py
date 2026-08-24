"""
Sistema de Ensamblaje Secuencial con MechArm270 y Visión Artificial (ArUco)
============================================================================

Este script controla un brazo robótico MechArm270 usando una cámara CSI para
detectar marcadores ArUco y ejecutar un proceso de ensamblaje en un orden
ESTRICTO, mediante una máquina de estados finitos (FSM).

Convención de marcadores ArUco:
    ID 1 -> Ubicación de la Pieza 1
    ID 2 -> Ubicación de la Pieza 2
    ID 3 -> Ubicación de la Pieza 3
    ID 0 -> Zona de ensamblaje (donde se sueltan todas las piezas)

Secuencia obligatoria (6 pasos, 0-indexado):
    Paso 0: ver ArUco 1 -> tomar Pieza 1
    Paso 1: ver ArUco 0 -> ensamblar Pieza 1
    Paso 2: ver ArUco 2 -> tomar Pieza 2
    Paso 3: ver ArUco 0 -> ensamblar Pieza 2
    Paso 4: ver ArUco 3 -> tomar Pieza 3
    Paso 5: ver ArUco 0 -> ensamblar Pieza 3 (fin del ciclo, se reinicia a Paso 0)

Cualquier marcador detectado que no corresponda al paso actual es ignorado,
por lo que el operador debe presentar las piezas en el orden correcto.

Requiere:
    - opencv-python (con módulo aruco)
    - pymycobot (librería del MechArm270)
    - Cámara CSI compatible con GStreamer/nvarguscamerasrc (Jetson Nano/Orin)
"""

import cv2
import cv2.aruco as aruco
import numpy as np
from pymycobot import MechArm270
import time

# ==========================================
# 1. FUNCIONES DE RUTINAS DEL BRAZO
# ==========================================

def rutina_agarrar(mc, pieza):
    """
    Ejecuta la secuencia cinemática para TOMAR una pieza desde su posición fija.

    Movimientos:
        1. Home/reposo.
        2. Aproximación (altura intermedia sobre la pieza).
        3. Abre el gripper antes de bajar (para no chocar con la pieza cerrado).
        4. Desciende hasta la altura de recogida.
        5. Cierra el gripper para sujetar la pieza.
        6. Regresa a la posición de aproximación (ya con la pieza sujeta).
        7. Regresa a home/reposo.

    Args:
        mc (MechArm270): Instancia de conexión con el brazo robótico.
        pieza (int): Número de la pieza que se está tomando. Solo se usa
            para el mensaje impreso en consola; no afecta el movimiento
            (las 3 piezas comparten la misma posición de recogida).

    Nota:
        Esta función asume que la pieza física a recoger siempre está
        colocada en la MISMA posición del espacio de trabajo, sin importar
        cuál de las 3 piezas sea. Si cada pieza estuviera en una posición
        distinta, esta función necesitaría ángulos diferentes por pieza.
    """
    print(f"--- TOMANDO PIEZA {pieza} ---")

    # 1. Posición de reposo/home
    mc.send_angles([-23.55, 0, -5.62, 0, 0, -1.84], 20)
    time.sleep(2)

    # 2. Posición intermedia de aproximación sobre la pieza
    mc.send_angles([-23.55, 110, -40, 0, 0, 0], 20)
    time.sleep(2)

    # 3. Abre el gripper (estado 0) antes de descender, para no golpear la pieza
    mc.set_gripper_state(0, 20, 1)

    # 4. Desciende hasta la altura de recogida de la pieza
    mc.send_angles([-23.54, 118, -15, -0.17, -32.04, 0], 20)
    time.sleep(5)  # espera larga para asegurar que el brazo llegó a la posición

    # 5. Cierra el gripper (estado 1) para sujetar firmemente la pieza
    mc.set_gripper_state(1, 20, 1)
    time.sleep(2)  # espera a que el gripper termine de cerrar

    # 6. Sube de vuelta a la posición intermedia, ya con la pieza sujeta
    mc.send_angles([-23.55, 110, -40, 0, 0, 0], 20)
    time.sleep(2)

    # 7. Regresa a home/reposo
    mc.send_angles([-23.55, 0, -5.62, 0, 0, -1.84], 20)

    print("Pieza tomada con éxito.")


def rutina_soltar(mc):
    """
    Ejecuta la secuencia cinemática para SOLTAR la pieza actualmente sujeta
    en la zona de ensamblaje (marcador ArUco 0).

    Movimientos:
        1. Home/reposo.
        2. Aproximación (altura intermedia sobre la zona de ensamblaje).
        3. Desciende hasta la altura de ensamblaje.
        4. Abre el gripper para soltar la pieza.
        5. Regresa a la posición de aproximación (ya sin la pieza).
        6. Regresa a home/reposo.

    Args:
        mc (MechArm270): Instancia de conexión con el brazo robótico.

    Nota:
        Esta rutina se reutiliza igual para ensamblar la Pieza 1, 2 y 3,
        ya que la zona de ensamblaje (ArUco 0) es una única posición fija.
    """
    print("--- ENSAMBLANDO EN POSICIÓN (ArUco 0) ---")

    # 1. Posición de reposo/home
    mc.send_angles([-23.55, 0, -5.62, 0, 0, -1.84], 20)
    time.sleep(2)

    # 2. Posición intermedia de aproximación sobre la zona de ensamblaje
    mc.send_angles([-23.55, 110, -40, 0, 0, 0], 20)
    time.sleep(2)

    # 3. Desciende hasta la altura de ensamblaje
    mc.send_angles([-23.54, 118, -15, -0.17, -32.04, 0], 20)
    time.sleep(5)  # espera larga para asegurar que el brazo llegó a la posición

    # 4. Abre el gripper (estado 0) para soltar la pieza en su lugar
    mc.set_gripper_state(0, 20, 1)
    time.sleep(2)  # espera a que el gripper termine de abrir

    # 5. Sube de vuelta a la posición intermedia, ya sin la pieza
    mc.send_angles([-23.55, 110, -40, 0, 0, 0], 20)
    time.sleep(2)

    # 6. Regresa a home/reposo
    mc.send_angles([-23.55, 0, -5.62, 0, 0, -1.84], 20)

    print("Ensamblaje completado.")


# ==========================================
# 2. CONFIGURACIÓN DE LA CÁMARA (GSTREAMER)
# ==========================================

def gstreamer_pipeline(sensor_id=0, capture_width=3264, capture_height=2464,
                        display_width=960, display_height=540, framerate=21,
                        flip_method=0):
    """
    Construye el string de pipeline de GStreamer para capturar video desde
    una cámara CSI en procesadores NVIDIA (Jetson Nano/Orin) vía nvarguscamerasrc.

    Args:
        sensor_id (int): índice del sensor de cámara CSI a usar.
        capture_width (int): ancho de captura nativo del sensor (resolución alta).
        capture_height (int): alto de captura nativo del sensor.
        display_width (int): ancho de salida ya redimensionado para procesamiento/visualización.
        display_height (int): alto de salida ya redimensionado.
        framerate (int): cuadros por segundo de captura.
        flip_method (int): método de volteo/rotación de imagen (0-7), según
            cómo esté montada físicamente la cámara.

    Returns:
        str: pipeline de GStreamer listo para pasarse a cv2.VideoCapture(..., cv2.CAP_GSTREAMER).
    """
    return (
        "nvarguscamerasrc sensor-id=%d ! video/x-raw(memory:NVMM), width=(int)%d, height=(int)%d, framerate=(fraction)%d/1 ! "
        "nvvidconv flip-method=%d ! video/x-raw, width=(int)%d, height=(int)%d, format=(string)BGRx ! "
        "videoconvert ! video/x-raw, format=(string)BGR ! appsink drop=True max-buffers=1 emit-signals=True"
        % (sensor_id, capture_width, capture_height, framerate, flip_method, display_width, display_height)
    )


print("Iniciando cámara CSI...")
cam = cv2.VideoCapture(gstreamer_pipeline(flip_method=2), cv2.CAP_GSTREAMER)

# Diccionario de ArUcos utilizado (marcadores 6x6 bits, 250 posibles IDs)
aruco_dict = cv2.aruco.getPredefinedDictionary(aruco.DICT_6X6_250)

# Parámetros por defecto del detector de ArUco
parameters = cv2.aruco.DetectorParameters()


# ==========================================
# 3. CONFIGURACIÓN DEL BRAZO MECHARM
# ==========================================

print("Conectando con MechArm270...")
# Modificar el puerto ('/dev/ttyACM0' o '/dev/ttyUSB0') según cómo lo reconozca el sistema
mc = MechArm270('/dev/ttyACM0', 115200)


# ==========================================
# 4. VARIABLES DE CONTROL LÓGICO (MÁQUINA DE ESTADOS)
# ==========================================

# rutina_ejecutada: actúa como "candado" (debounce) para que, mientras el
# marcador siga visible en cámara, no se dispare la misma rutina en cada
# frame. Solo se libera cuando la cámara deja de ver marcadores.
rutina_ejecutada = False

# paso_secuencia: puntero al estado actual de la máquina de estados (0 a 5).
# Determina qué marcador ArUco es válido esperar en cada momento.
paso_secuencia = 0

print("\nLISTO: Esperando la Pieza 1 (ArUco 1) para comenzar el ensamblaje...")


# ==========================================
# 5. BUCLE PRINCIPAL DE ENSAMBLAJE
# ==========================================

while True:
    # Captura un frame de la cámara
    ret, frame = cam.read()
    if not ret:
        print("Error al leer el fotograma. Saliendo...")
        break

    # Convierte a escala de grises, requerido por el detector de ArUco
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

    # Detecta marcadores ArUco en la imagen.
    # corners: coordenadas de las esquinas de cada marcador detectado.
    # ids: arreglo con los IDs detectados (None si no hay ninguno).
    corners, ids, _ = aruco.detectMarkers(gray, aruco_dict, parameters=parameters)

    # --- Overlay informativo en pantalla ---
    # Muestra en texto qué paso de la secuencia se está esperando actualmente,
    # útil para que el operador sepa qué pieza/marcador presentar a la cámara.
    texto_pasos = [
        "Esperando: Pieza 1",
        "Esperando: Ensamblar (0)",
        "Esperando: Pieza 2",
        "Esperando: Ensamblar (0)",
        "Esperando: Pieza 3",
        "Esperando: Ensamblaje Final (0)",
    ]

    cv2.putText(
        frame,
        f"Paso {paso_secuencia}: {texto_pasos[paso_secuencia]}",
        (10, 30),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.8,
        (0, 255, 255),
        2,
    )

    if ids is not None:
        # Dibuja los contornos y el ID de cada marcador detectado (solo visual)
        frame = aruco.drawDetectedMarkers(frame, corners, ids)

        # Solo evaluamos transiciones de estado si no acabamos de ejecutar
        # una rutina para este mismo marcador (evita repeticiones).
        if not rutina_ejecutada:
            # Aplana el arreglo de IDs (ej. [[1]] -> [1]) para facilitar la búsqueda
            ids_aplanados = ids.flatten()

            # ------------------------------------------------------------
            # MÁQUINA DE ESTADOS: cada rama solo se activa si paso_secuencia
            # coincide con el estado esperado Y el marcador correcto está
            # presente en cámara. Cualquier otra combinación se ignora,
            # forzando el orden estricto Pieza1 -> 0 -> Pieza2 -> 0 -> Pieza3 -> 0.
            # ------------------------------------------------------------

            # PASO 0: TOMAR PIEZA 1 (requiere ArUco 1)
            if paso_secuencia == 0 and 1 in ids_aplanados:
                print("\n[Paso 0] ArUco 1 detectado.")
                rutina_agarrar(mc, pieza=1)
                paso_secuencia = 1
                rutina_ejecutada = True
                print("Lleva el brazo a la zona de ensamblaje (ArUco 0)...")

            # PASO 1: ENSAMBLAR PIEZA 1 (requiere ArUco 0)
            elif paso_secuencia == 1 and 0 in ids_aplanados:
                print("\n[Paso 1] ArUco 0 detectado.")
                rutina_soltar(mc)
                paso_secuencia = 2
                rutina_ejecutada = True
                print("Esperando la Pieza 2 (ArUco 2)...")

            # PASO 2: TOMAR PIEZA 2 (requiere ArUco 2)
            elif paso_secuencia == 2 and 2 in ids_aplanados:
                print("\n[Paso 2] ArUco 2 detectado.")
                rutina_agarrar(mc, pieza=2)
                paso_secuencia = 3
                rutina_ejecutada = True
                print("Lleva el brazo a la zona de ensamblaje (ArUco 0)...")

            # PASO 3: ENSAMBLAR PIEZA 2 (requiere ArUco 0)
            elif paso_secuencia == 3 and 0 in ids_aplanados:
                print("\n[Paso 3] ArUco 0 detectado.")
                rutina_soltar(mc)
                paso_secuencia = 4
                rutina_ejecutada = True
                print("Esperando la Pieza 3 (ArUco 3)...")

            # PASO 4: TOMAR PIEZA 3 (requiere ArUco 3)
            elif paso_secuencia == 4 and 3 in ids_aplanados:
                print("\n[Paso 4] ArUco 3 detectado.")
                rutina_agarrar(mc, pieza=3)
                paso_secuencia = 5
                rutina_ejecutada = True
                print("Lleva el brazo a la zona de ensamblaje (ArUco 0) para terminar...")

            # PASO 5: ENSAMBLAR PIEZA 3 (requiere ArUco 0) -> FIN DEL CICLO
            elif paso_secuencia == 5 and 0 in ids_aplanados:
                print("\n[Paso 5] ArUco 0 detectado.")
                rutina_soltar(mc)
                print("\n¡PROCESO DE ENSAMBLAJE (1-0-2-0-3-0) COMPLETADO CON ÉXITO!")

                # Reiniciamos la máquina de estados para un nuevo ciclo de ensamblaje
                paso_secuencia = 0
                rutina_ejecutada = True
                print("Reiniciando línea... Esperando Pieza 1 (ArUco 1) para un nuevo ciclo.")

            else:
                # Se detectó un marcador válido en general, pero no corresponde
                # al paso actual de la secuencia (ej. mostrar ArUco 3 en el Paso 0).
                # Se ignora intencionalmente para no romper el orden del proceso.
                pass

    else:
        # Si la cámara no detecta ningún marcador, se libera el "candado"
        # (rutina_ejecutada) para permitir que la siguiente detección válida
        # dispare la rutina correspondiente.
        rutina_ejecutada = False

    # Muestra el frame (con overlay y marcadores dibujados) en una ventana
    cv2.imshow("CSI Camera", frame)

    # Espera 1 ms por una tecla; si se presiona ESC (código 27), termina el programa
    if cv2.waitKey(1) == 27:
        break

# Libera la cámara y cierra las ventanas de OpenCV al finalizar
cam.release()
cv2.destroyAllWindows()
