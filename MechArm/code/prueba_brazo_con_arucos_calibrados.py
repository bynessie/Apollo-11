import os
import time
import cv2
import cv2.aruco as aruco
import numpy as np
from pymycobot import MechArm270

# ==========================================
# 1. PARÁMETROS Y CALIBRACIÓN
# ==========================================

# Ruta del archivo .npz generado durante la calibración de la cámara
# (debe contener camera_matrix, dist_coeffs, image_width e image_height)
CALIBRATION_FILE = "calibracion_camara.npz"

# Longitud del lado del marcador ArUco impreso, en metros.
# Debe coincidir EXACTAMENTE con el tamaño físico real, ya que se usa
# para calcular la pose (posición y orientación) del marcador.
MARKER_LENGTH_M = 0.15  # Lado del ArUco en metros (15 cm)

# --- Criterios de activación exactos ---
# Ventana de tolerancia alrededor del centro óptico (X=0, Y=0) en centímetros.
# Si |X| y |Y| están dentro de este rango, se considera que el marcador
# está "centrado" respecto a la cámara.
TOLERANCIA_XY = 0.5  # +/- 0.5 cm en X e Y (alrededor de 0)

# Distancia (profundidad) objetivo entre la cámara y el marcador, en cm.
# Representa la posición ideal en el eje Z para disparar la rutina.
OBJETIVO_Z = 20.0  # 20 cm de distancia focal/profundidad

# Tolerancia permitida alrededor de OBJETIVO_Z, en centímetros.
TOLERANCIA_Z = 0.5  # +/- 0.5 cm en Z

# --- Estados de la Máquina de Estados ---
# El sistema alterna entre dos fases: primero espera el marcador de "tomar"
# y, una vez completada esa rutina, espera el marcador de "dejar".
ESTADO_ESPERANDO_TOMAR = 0  # Solo responderá al ArUco 0
ESTADO_ESPERANDO_DEJAR = 1  # Solo responderá al ArUco 1


# ==========================================
# 2. RUTINAS DEL BRAZO MECHARM
# ==========================================
def rutina_agarrar(mc):
    """
    Secuencia de movimientos para TOMAR el objeto.
    Se ejecuta cuando el marcador ArUco ID 0 está detectado y centrado
    dentro de la tolerancia definida.

    Parámetros:
        mc: instancia de MechArm270 ya conectada, usada para enviar
            comandos de ángulos articulares y de la pinza.
    """
    print("\n[MÁQUINA DE ESTADOS] -> Ejecutando RUTINA DE TOMAR (ArUco 0)...")

    # 1. Posición neutral/"home" de partida
    mc.send_angles([-23.55, 0, -5.62, 0, 0, -1.84], 20)
    time.sleep(2)  # Espera a que el brazo complete el movimiento

    # 2. Se acerca a la zona donde está el objeto a recoger
    mc.send_angles([-23.55, 110, -40, 0, 0, 0], 20)
    time.sleep(2)

    # 3. Abre la pinza (0 = abierta) antes de tomar el objeto
    mc.set_gripper_state(0, 20, 1)

    # 4. Desciende/avanza hacia el punto exacto de agarre
    mc.send_angles([-23.54, 118, -15, -0.17, -32.04, 0], 20)
    time.sleep(5)  # Espera más larga: movimiento fino de aproximación

    # 5. Cierra la pinza (1 = cerrada) para sujetar el objeto
    mc.set_gripper_state(1, 20, 1)
    time.sleep(2)  # Da tiempo a que la pinza cierre firmemente

    # 6. Regresa a la posición intermedia con el objeto sujeto
    mc.send_angles([-23.55, 110, -40, 0, 0, 0], 20)
    time.sleep(2)

    # 7. Vuelve a la posición neutral/"home"
    mc.send_angles([-23.55, 0, -5.62, 0, 0, -1.84], 20)

    print("-> Rutina de tomar completada. Estado cambiado a: ESPERANDO DEJAR\n")


def rutina_soltar(mc):
    """
    Secuencia de movimientos para DEJAR el objeto en el punto de entrega.
    Se ejecuta cuando el marcador ArUco ID 1 está detectado y centrado
    dentro de la tolerancia definida.

    Es simétrica a rutina_agarrar, pero abre la pinza al final en vez
    de cerrarla.

    Parámetros:
        mc: instancia de MechArm270 ya conectada.
    """
    print("\n[MÁQUINA DE ESTADOS] -> Ejecutando RUTINA DE DEJAR (ArUco 1)...")

    # 1. Posición neutral/"home" de partida
    mc.send_angles([-23.55, 0, -5.62, 0, 0, -1.84], 20)
    time.sleep(2)

    # 2. Se acerca a la zona de entrega
    mc.send_angles([-23.55, 110, -40, 0, 0, 0], 20)
    time.sleep(2)

    # 3. Avanza hacia el punto exacto de entrega (pinza aún cerrada,
    #    sosteniendo el objeto)
    mc.send_angles([-23.54, 118, -15, -0.17, -32.04, 0], 20)
    time.sleep(5)

    # 4. Abre la pinza (0 = abierta) para soltar el objeto
    mc.set_gripper_state(0, 20, 1)
    time.sleep(2)

    # 5. Regresa a la posición intermedia, ya sin el objeto
    mc.send_angles([-23.55, 110, -40, 0, 0, 0], 20)
    time.sleep(2)

    # 6. Vuelve a la posición neutral/"home"
    mc.send_angles([-23.55, 0, -5.62, 0, 0, -1.84], 20)

    print("-> Rutina de dejar completada. Estado cambiado a: ESPERANDO TOMAR\n")


# ==========================================
# 3. FUNCIONES DE CÁMARA
# ==========================================
def gstreamer_pipeline(
    sensor_id=0,
    capture_width=3264,
    capture_height=2464,
    display_width=960,
    display_height=540,
    framerate=21,
    flip_method=2,
):
    """
    Construye el string de pipeline de GStreamer necesario para leer
    una cámara CSI en placas NVIDIA Jetson usando el plugin nvarguscamerasrc.

    Parámetros:
        sensor_id (int): índice del sensor CSI a utilizar (0 por defecto).
        capture_width/capture_height (int): resolución nativa de captura
            del sensor antes de escalar.
        display_width/display_height (int): resolución final de salida
            tras el escalado con nvvidconv.
        framerate (int): cuadros por segundo solicitados al sensor.
        flip_method (int): corrección de orientación de imagen
            (2 = rotación de 180°, útil según cómo esté montada la cámara).

    Retorna:
        str: pipeline completo listo para pasar a cv2.VideoCapture(..., cv2.CAP_GSTREAMER)
    """
    return (
        "nvarguscamerasrc sensor-id=%d ! "
        "video/x-raw(memory:NVMM), width=(int)%d, height=(int)%d, "
        "framerate=(fraction)%d/1 ! "
        "nvvidconv flip-method=%d ! "
        "video/x-raw, width=(int)%d, height=(int)%d, format=(string)BGRx ! "
        "videoconvert ! "
        "video/x-raw, format=(string)BGR ! "
        "appsink drop=True max-buffers=1 emit-signals=True"
        % (
            sensor_id,
            capture_width,
            capture_height,
            framerate,
            flip_method,
            display_width,
            display_height,
        )
    )


def load_calibration(filename):
    """
    Carga los parámetros de calibración de la cámara desde un archivo .npz.

    El archivo debe contener las siguientes claves:
        - camera_matrix: matriz intrínseca 3x3 de la cámara
        - dist_coeffs: coeficientes de distorsión de la lente
        - image_width, image_height: resolución usada durante la calibración

    Parámetros:
        filename (str): ruta al archivo .npz de calibración.

    Retorna:
        tuple: (camera_matrix, dist_coeffs, (image_width, image_height))

    Lanza:
        FileNotFoundError: si el archivo no existe en la ruta indicada.
    """
    if not os.path.exists(filename):
        raise FileNotFoundError(f"Archivo de calibración '{filename}' no encontrado.")

    data = np.load(filename)
    return (
        data["camera_matrix"].astype(np.float64),
        data["dist_coeffs"].astype(np.float64),
        (int(data["image_width"]), int(data["image_height"])),
    )


def scale_camera_matrix(camera_matrix, calibration_size, frame_size):
    """
    Reescala la matriz intrínseca de la cámara cuando la resolución de
    captura en vivo (frame_size) difiere de la resolución usada durante
    la calibración (calibration_size).

    Esto es necesario porque los parámetros focales (fx, fy) y el punto
    principal (cx, cy) dependen de la resolución de la imagen; si la
    cámara entrega frames en otro tamaño, hay que ajustarlos proporcionalmente
    para que la estimación de pose siga siendo precisa.

    Parámetros:
        camera_matrix (np.ndarray): matriz intrínseca original (3x3),
            calculada durante la calibración.
        calibration_size (tuple): (ancho, alto) usados durante la calibración.
        frame_size (tuple): (ancho, alto) del frame actual de la cámara.

    Retorna:
        np.ndarray: matriz intrínseca ajustada a la resolución actual.
    """
    calib_w, calib_h = calibration_size
    frame_w, frame_h = frame_size

    # Si la resolución no cambió, no hace falta reescalar nada
    if (calib_w, calib_h) == (frame_w, frame_h):
        return camera_matrix.copy()

    # Factores de escala en X e Y
    sx, sy = frame_w / calib_w, frame_h / calib_h

    scaled = camera_matrix.copy()
    scaled[0, 0] *= sx  # fx
    scaled[0, 2] *= sx  # cx
    scaled[1, 1] *= sy  # fy
    scaled[1, 2] *= sy  # cy
    return scaled


def create_aruco_parameters():
    """
    Crea el objeto de parámetros del detector ArUco de forma compatible
    con distintas versiones de OpenCV, ya que la API cambió entre versiones:
        - Versiones nuevas: aruco.DetectorParameters()
        - Versiones antiguas: aruco.DetectorParameters_create()

    Retorna:
        Objeto de parámetros del detector, listo para usar en
        aruco.detectMarkers(...).
    """
    if hasattr(aruco, "DetectorParameters"):
        return aruco.DetectorParameters()
    return aruco.DetectorParameters_create()


# ==========================================
# 4. BUCLE PRINCIPAL (MÁQUINA DE ESTADOS)
# ==========================================
def main():
    # --- Carga de calibración de cámara ---
    try:
        camera_matrix, dist_coeffs, calibration_size = load_calibration(
            CALIBRATION_FILE
        )
    except Exception as e:
        print(f"ERROR al cargar calibración: {e}")
        return  # Sin calibración no se puede estimar pose; se aborta

    # --- Conexión con el brazo robótico ---
    print("Conectando con MechArm270...")
    # Ajustar el puerto serie ("/dev/ttyACM0") y baudrate (115200) según el sistema
    mc = MechArm270("/dev/ttyACM0", 115200)

    # --- Apertura de la cámara CSI mediante el pipeline de GStreamer ---
    print("Iniciando cámara CSI...")
    cam = cv2.VideoCapture(gstreamer_pipeline(), cv2.CAP_GSTREAMER)
    if not cam.isOpened():
        print("ERROR: No se pudo abrir la cámara CSI")
        return

    # Diccionario ArUco a usar (define el conjunto de patrones válidos)
    aruco_dict = aruco.getPredefinedDictionary(aruco.DICT_6X6_250)
    parameters = create_aruco_parameters()

    # Caché de la matriz de cámara ajustada, para no recalcularla en cada frame
    # a menos que cambie la resolución del stream
    adjusted_camera_matrix = None
    current_size = None

    # Estado inicial de la máquina de estados: se espera el marcador de "tomar"
    estado_brazo = ESTADO_ESPERANDO_TOMAR

    # --- Bucle principal de video ---
    while True:
        ret, frame = cam.read()
        if not ret or frame is None:
            # Frame no disponible o cámara desconectada: se termina el bucle
            break

        h, w = frame.shape[:2]
        frame_size = (w, h)

        # Si es el primer frame o cambió la resolución, reescalar la matriz
        # intrínseca para que coincida con el tamaño real del frame
        if adjusted_camera_matrix is None or frame_size != current_size:
            adjusted_camera_matrix = scale_camera_matrix(
                camera_matrix, calibration_size, frame_size
            )
            current_size = frame_size

        # Conversión a escala de grises: requerida por el detector ArUco
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        # Detección de marcadores ArUco en el frame actual
        # corners: lista de esquinas de cada marcador detectado
        # ids: arreglo con los IDs correspondientes
        corners, ids, _ = aruco.detectMarkers(
            gray, aruco_dict, parameters=parameters
        )

        # --- Overlay de texto con el estado global actual ---
        texto_estado_global = (
            "ESPERANDO: TOMAR (ID 0)"
            if estado_brazo == ESTADO_ESPERANDO_TOMAR
            else "ESPERANDO: DEJAR (ID 1)"
        )
        cv2.putText(
            frame,
            f"ESTADO ACTUAL: {texto_estado_global}",
            (20, 35),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65,
            (255, 255, 0),  # Color cian/amarillo (BGR)
            2,
        )

        # --- Procesamiento de marcadores detectados (si los hay) ---
        if ids is not None and len(ids) > 0:
            # Dibuja el contorno y el ID de cada marcador sobre el frame
            aruco.drawDetectedMarkers(frame, corners, ids)

            # Estima la pose (rotación y traslación) de cada marcador
            # respecto a la cámara, usando el tamaño físico conocido
            rvecs, tvecs, _ = aruco.estimatePoseSingleMarkers(
                corners, MARKER_LENGTH_M, adjusted_camera_matrix, dist_coeffs
            )

            # Itera sobre cada marcador detectado en el frame
            for i, marker_id in enumerate(ids.flatten()):
                rvec = rvecs[i][0]  # Vector de rotación (Rodrigues)
                tvec = tvecs[i][0]  # Vector de traslación [X, Y, Z] en metros

                # Conversión de metros a centímetros para facilitar la lectura
                x_cm = tvec[0] * 100.0
                y_cm = tvec[1] * 100.0
                z_cm = tvec[2] * 100.0

                # Centro del marcador en píxeles, para ubicar el texto overlay
                c = corners[i][0]
                center_x = int(np.mean(c[:, 0]))
                center_y = int(np.mean(c[:, 1]))

                # --- Evaluación de tolerancias ---
                en_rango_x = abs(x_cm) <= TOLERANCIA_XY
                en_rango_y = abs(y_cm) <= TOLERANCIA_XY
                en_rango_z = abs(z_cm - OBJETIVO_Z) <= TOLERANCIA_Z

                # El marcador se considera "en posición" solo si cumple
                # las tres condiciones simultáneamente
                en_posicion = en_rango_x and en_rango_y and en_rango_z

                # Dibuja los ejes 3D (X, Y, Z) sobre el marcador detectado,
                # útil para verificar visualmente la orientación estimada
                cv2.drawFrameAxes(
                    frame,
                    adjusted_camera_matrix,
                    dist_coeffs,
                    rvec,
                    tvec,
                    MARKER_LENGTH_M * 0.5,
                )

                # ============================================
                # LÓGICA DE CONTROL POR ESTADO
                # ============================================
                if estado_brazo == ESTADO_ESPERANDO_TOMAR:
                    # En este estado solo interesa el marcador ID 0
                    if marker_id == 0:
                        if en_posicion:
                            # Marcador centrado y a la distancia correcta:
                            # dispara la rutina de agarre
                            color_texto = (0, 255, 0)  # Verde: acción en curso
                            estado_str = "ID 0: EJECUTANDO TOMAR"
                            rutina_agarrar(mc)
                            # Transición de estado tras finalizar la rutina
                            estado_brazo = ESTADO_ESPERANDO_DEJAR
                        else:
                            # Marcador correcto pero fuera de tolerancia:
                            # se pide alinear
                            color_texto = (0, 0, 255)  # Rojo: fuera de rango
                            estado_str = "ID 0: ALINEAR EN CENTRO"
                    else:
                        # Se detectó un marcador que no corresponde
                        # al estado actual (por ejemplo, ID 1 antes de tiempo)
                        color_texto = (128, 128, 128)  # Gris: ignorado
                        estado_str = f"ID {marker_id}: FUERA DE SECUENCIA"

                elif estado_brazo == ESTADO_ESPERANDO_DEJAR:
                    # En este estado solo interesa el marcador ID 1
                    if marker_id == 1:
                        if en_posicion:
                            color_texto = (0, 255, 0)
                            estado_str = "ID 1: EJECUTANDO DEJAR"
                            rutina_soltar(mc)
                            # Transición de estado tras finalizar la rutina
                            estado_brazo = ESTADO_ESPERANDO_TOMAR
                        else:
                            color_texto = (0, 0, 255)
                            estado_str = "ID 1: ALINEAR EN CENTRO"
                    else:
                        color_texto = (128, 128, 128)
                        estado_str = f"ID {marker_id}: FUERA DE SECUENCIA"

                # --- Overlay de texto con el estado del marcador individual ---
                text1 = f"{estado_str}"
                text2 = f"X:{x_cm:.2f} Y:{y_cm:.2f} Z:{z_cm:.2f}cm"

                # Línea 1: estado/acción respecto a este marcador
                cv2.putText(
                    frame,
                    text1,
                    (center_x - 90, center_y - 25),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.55,
                    color_texto,
                    2,
                )
                # Línea 2: coordenadas numéricas X, Y, Z en centímetros
                cv2.putText(
                    frame,
                    text2,
                    (center_x - 110, center_y + 25),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.45,
                    (255, 255, 255),  # Blanco
                    1,
                )

        # Muestra el frame anotado en una ventana
        cv2.imshow("Control MechArm - Máquina de Estados Alternada", frame)

        # Sale del bucle si se presiona ESC (27) o 'q'
        if cv2.waitKey(1) & 0xFF in (27, ord("q")):
            break

    # --- Liberación de recursos al finalizar ---
    cam.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
