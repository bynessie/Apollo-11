"""
Rutina de SOLTAR para el brazo robótico MechArm270.

Este script conecta con el brazo y ejecuta una secuencia fija de movimientos
para dejar un objeto previamente sujetado: se posiciona sobre el punto de
entrega, baja, abre el gripper para soltarlo, y regresa a la posición de reposo.
"""

from pymycobot import MechArm270
import time

# Conexión serial con el brazo robótico.
# '/dev/ttyACM0' -> puerto serie donde está conectado el MechArm270.
# 115200 -> velocidad de baudios de la comunicación.
mc = MechArm270('/dev/ttyACM0', 115200)

# --- Paso 1: posición de reposo/home ---
# Mueve las 6 articulaciones a sus ángulos iniciales, a velocidad 20.
mc.send_angles([(-23.55), 0, (-5.62), 0, 0, (-1.84)], 20)
time.sleep(2)  # espera a que el brazo termine de moverse

# --- Paso 2: posición intermedia de aproximación ---
# Levanta/gira el brazo para acercarse a la zona de entrega.
mc.send_angles([(-23.55), 110, (-40), 0, 0, 0], 20)
time.sleep(2)

# --- Paso 3: bajar hacia el punto de entrega ---
# Ajusta los ángulos para descender y ubicar el objeto (ya sujetado) en el lugar donde se soltará.
mc.send_angles([(-23.54), 118, (-15), (-0.17), (-32.04), 0], 20)
time.sleep(5)  # espera más larga para asegurar que el brazo llegó bien a la posición

# --- Paso 4: abrir el gripper (soltar el objeto) ---
# set_gripper_state(0, 20, 1):
#   0  -> abrir gripper
#   20 -> velocidad del gripper
#   1  -> modo/ID de gripper (según configuración del equipo)
mc.set_gripper_state(0, 20, 1)
time.sleep(2)  # espera a que el gripper termine de abrir y el objeto quede liberado

# --- Paso 5: regresar a posición intermedia (ya sin el objeto) ---
mc.send_angles([(-23.55), 110, (-40), 0, 0, 0], 20)
time.sleep(2)

# --- Paso 6: regresar a posición de reposo/home ---
mc.send_angles([(-23.55), 0, (-5.62), 0, 0, (-1.84)], 20)
