"""
Rutina de AGARRE para el brazo robótico MechArm270.

Este script conecta con el brazo y ejecuta una secuencia fija de movimientos
para tomar un objeto: se posiciona sobre él, abre el gripper, baja, cierra
el gripper para sujetarlo, y regresa a la posición de reposo.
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
# Levanta/gira el brazo para acercarse a la zona donde está el objeto.
mc.send_angles([(-23.55), 110, (-40), 0, 0, 0], 20)
time.sleep(2)

# --- Paso 3: abrir el gripper ---
# set_gripper_state(0, 20, 1):
#   0  -> abrir gripper
#   20 -> velocidad del gripper
#   1  -> modo/ID de gripper (según configuración del equipo)
mc.set_gripper_state(0, 20, 1)

# --- Paso 4: bajar hacia el objeto ---
# Ajusta los ángulos para descender y ubicar el gripper justo sobre el objeto.
mc.send_angles([(-23.54), 118, (-15), (-0.17), (-32.04), 0], 20)
time.sleep(5)  # espera más larga para asegurar que el brazo llegó bien a la posición

# --- Paso 5: cerrar el gripper (sujetar el objeto) ---
# set_gripper_state(1, 20, 1):
#   1  -> cerrar gripper
mc.set_gripper_state(1, 20, 1)
time.sleep(2)  # espera a que el gripper termine de cerrar y sujete firme

# --- Paso 6: regresar a posición intermedia (con el objeto ya sujetado) ---
mc.send_angles([(-23.55), 110, (-40), 0, 0, 0], 20)
time.sleep(2)

# --- Paso 7: regresar a posición de reposo/home ---
mc.send_angles([(-23.55), 0, (-5.62), 0, 0, (-1.84)], 20)
