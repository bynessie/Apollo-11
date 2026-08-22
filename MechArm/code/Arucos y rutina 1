"""
Control de brazo robótico MechArm270 mediante detección de marcadores ArUco.

Este script usa una cámara CSI (Jetson Nano/Xavier con GStreamer) para detectar
marcadores ArUco en tiempo real. Dependiendo del ID del marcador detectado,
el brazo ejecuta una rutina distinta:
    - ArUco ID 0 -> rutina de AGARRE (tomar objeto)
    - ArUco ID 1 -> rutina de SOLTAR (dejar objeto)

Requiere:
    - opencv-python (con módulo aruco)
    - pymycobot (librería del MechArm270)
    - Cámara CSI compatible con GStreamer/nvarguscamerasrc
"""

import cv2
import cv2.aruco as aruco
import numpy as np
from pymycobot import MechArm270
import time


# ============================================================
# 1. FUNCIONES DE RUTINAS DEL BRAZO
# ============================================================

def rutina_agarrar(mc):
    """
    Ejecuta la secuencia de movimientos para AGARRAR un objeto.

    Secuencia:
        1. Va a posición de "home"/reposo.
        2. Se mueve hacia la posición de aproximación al objeto.
        3. Abre el gripper.
        4. Baja hacia el objeto.
        5. Cierra el gripper (agarra el objeto).
        6. Regresa a posición de aproximación.
        7. Regresa a posición de reposo.

    Parámetros:
        mc (MechArm270): instancia conectada al brazo robótico.
    
    # Posición de reposo/home
    mc.send_angles([-23.55, 0, -5.62, 0, 0, -1.84], 20)
    time.sleep(2)

    # Posición intermedia de aproximación
    mc.send_angles([-23.55, 110, -40, 0, 0, 0], 20)
    time.sleep(2)

    # Abre el gripper (estado 0 = abierto) antes de bajar a tomar el objeto
    mc.set_gripper_state(0, 20, 1)

    # Baja hacia el objeto a tomar
    mc.send_angles([-23.54, 118, -15, -0.17, -32.04, 0], 20)
    time.sleep(5)  # tiempo de espera para asegurar que el brazo llegó a la posición

    # Cierra el gripper (estado 1 = cerrado) para sujetar el objeto
    mc.set_gripper_state(1, 20, 1)
    time.sleep(2)

    # Regresa a posición intermedia con el objeto sujetado
    mc.send_angles([-23.55, 110, -40, 0, 0, 0], 20)
    time.sleep(2)

    # Regresa a posición de reposo/home
    mc.send_angles([-23.55, 0, -5.62, 0, 0, -1.84], 20)

    

def rutina_soltar(mc):
    """
    Ejecuta la secuencia de movimientos para SOLTAR un objeto previamente agarrado.

    Secuencia:
        1. Va a posición de "home"/reposo.
        2. Se mueve hacia la posición de aproximación.
        3. Baja hacia el punto de entrega.
        4. Abre el gripper (suelta el objeto).
        5. Regresa a posición de aproximación.
        6. Regresa a posición de reposo.

    Parámetros:
        mc (MechArm270): instancia conectada al brazo robótico.
    
    # Posición de reposo/home
    mc.send_angles([-23.55, 0, -5.62, 0, 0, -1.84], 20)
    time.sleep(2)

    # Posición intermedia de aproximación
    mc.send_angles([-23.55, 110, -40, 0, 0, 0], 20)
    time.sleep(2)

    # Baja hacia el punto donde se soltará el objeto
    mc.send_angles([-23.54, 118, -15, -0.17, -32.04, 0], 20)
    time.sleep(5)  # tiempo de espera para asegurar que el brazo llegó a la posición

    # Abre el gripper (estado 0 = abierto) para soltar el objeto
    mc.set_gripper_state(0, 20, 1)
    time.sleep(2)

    # Regresa a posición intermedia
    mc.send_angles([-23.55, 110, -40, 0, 0, 0], 20)
    time.sleep(2)

    # Regresa a posición de reposo/home
    mc.send_angles([-23.55, 0, -5.62, 0, 0, -1.84], 20)

    print("Rutina de soltar finalizada.")


# ============================================================
# 2. CONFIGURACIÓN DE LA CÁMARA (CSI vía GStreamer)
# ============================================================

def gstreamer_pipeline(
    sensor_id=0,
    capture_width=3264,
    capture_height=2464,
    display_width=960,
    display_height=540,
    framerate=21,
    flip_method=0,
):
    """
    Construye el string de pipeline de GStreamer para capturar video desde
    una cámara CSI (típico en Jetson Nano/Xavier) usando nvarguscamerasrc.

    Parámetros:
        sensor_id (int): índice del sensor de cámara CSI a usar.
        capture_width (int): ancho de captura nativo del sensor.
        capture_height (int): alto de captura nativo del sensor.
        display_width (int): ancho de salida ya redimensionado.
        display_height (int): alto de salida ya redimensionado.
        framerate (int): cuadros por segundo de captura.
        flip_method (int): método de volteo/rotación de imagen (0-7),
            útil si la cámara está montada al revés o de lado.

    Retorna:
        str: pipeline de GStreamer listo para usarse con cv2.VideoCapture.
    """
    return (
        "nvarguscamerasrc sensor-id=%d ! video/x-raw(memory:NVMM), width=(int)%d, height=(int)%d, framerate=(fraction)%d/1 ! "
        "nvvidconv flip-method=%d ! video/x-raw, width=(int)%d, height=(int)%d, format=(string)BGRx ! "
        "videoconvert ! video/x-raw, format=(string)BGR ! appsink drop=True max-buffers=1 emit-signals=True"
        % (sensor_id, capture_width, capture_height, framerate, flip_method, display_width, display_height)
    )


print("Iniciando cámara...")

# Abre la cámara CSI usando el pipeline de GStreamer configurado arriba.
# flip_method=2 rota la imagen 180° (ajustar según orientación física de la cámara).
cam = cv2.VideoCapture(gstreamer_pipeline(flip_method=2), cv2.CAP_GSTREAMER)

# Diccionario de marcadores ArUco a usar (6x6 bits, 250 marcadores posibles).
aruco_dict = cv2.aruco.getPredefinedDictionary(aruco.DICT_6X6_250)

# Parámetros por defecto para el detector de ArUco.
parameters = cv2.aruco.DetectorParameters()


# ============================================================
# 3. CONFIGURACIÓN DEL BRAZO MECHARM
# ============================================================

print("Conectando con MechArm270...")

# Conexión serial con el brazo robótico (ajustar el puerto según el sistema).
mc = MechArm270('/dev/ttyACM0', 115200)

# Bandera de control: evita que la rutina se dispare múltiples veces
# mientras el mismo marcador ArUco siga visible en cámara.
rutina_ejecutada = False


# ============================================================
# 4. BUCLE PRINCIPAL
# ============================================================

while True:
    # Captura un frame de la cámara.
    ret, frame = cam.read()
    if not ret:
        # Si no se pudo leer el frame (cámara desconectada/error), termina el loop.
        break

    # Convierte a escala de grises, requerido por el detector de ArUco.
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

    # Detecta marcadores ArUco en la imagen.
    # corners: coordenadas de las esquinas de cada marcador detectado.
    # ids: arreglo con los IDs de los marcadores detectados (None si no hay ninguno).
    corners, ids, _ = aruco.detectMarkers(gray, aruco_dict, parameters=parameters)

    if ids is not None:
        # Dibuja los marcadores detectados sobre el frame (para visualización).
        frame = aruco.drawDetectedMarkers(frame, corners, ids)

        if not rutina_ejecutada:
            # Aplana el arreglo de IDs (ej. [[0], [1]] -> [0, 1]) para
            # poder buscar fácilmente si un ID específico está presente.
            ids_aplanados = ids.flatten()

            if 0 in ids_aplanados:
                # Se detectó el marcador 0 -> ejecutar rutina de agarre.
                rutina_agarrar(mc)
                rutina_ejecutada = True

            elif 1 in ids_aplanados:
                # Se detectó el marcador 1 -> ejecutar rutina de soltar.
                rutina_soltar(mc)
                rutina_ejecutada = True

    else:
        # Si no hay ningún marcador visible, se resetea la bandera para
        # permitir que la rutina se vuelva a ejecutar la próxima vez
        # que aparezca un marcador válido.
        rutina_ejecutada = False

    # Muestra el frame (con marcadores dibujados, si los hay) en una ventana.
    cv2.imshow("CSI Camera", frame)

    # Espera 1 ms por una tecla; si se presiona ESC (código 27), rompe el loop.
    if cv2.waitKey(1) == 27:
        break

# Libera la cámara y cierra las ventanas de OpenCV al finalizar.
cam.release()
cv2.destroyAllWindows()
