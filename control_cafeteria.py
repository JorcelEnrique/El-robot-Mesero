import time
import math
import csv
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

# ---------------------------------------------------------
# 1. CONEXIÓN CON COPPELIASIM
# ---------------------------------------------------------
client = RemoteAPIClient()
sim = client.require('sim')

# Detener cualquier simulación previa y empezar de cero
sim.stopSimulation()
time.sleep(0.5)
sim.startSimulation()

# ---------------------------------------------------------
# 2. OBTENER HANDLES DEL ROBOT, MOTORES Y SENSORES
# ---------------------------------------------------------
robot = sim.getObject('/PioneerP3DX')
motor_izq = sim.getObject('/PioneerP3DX/leftMotor')
motor_der = sim.getObject('/PioneerP3DX/rightMotor')

# Solo los 4 sensores frontales centrales (2 al 5) para ignorar los costados
sensores_frontales = []
for i in range(2, 6):
    sensores_frontales.append(sim.getObject(f'/PioneerP3DX/ultrasonicSensor[{i}]'))

# Waypoints (Dummies)
nombres_base = ['Home', 'Mesa1', 'Mesa2', 'Mesa3', 'Mesa4']
dummies = {}
for nombre in nombres_base:
    dummies[nombre] = sim.getObject(f'/{nombre}')

# Intentar cargar 'Centro' si lo creaste en el pasillo
try:
    dummies['Centro'] = sim.getObject('/Centro')
    ruta = ['Home', 'Centro', 'Mesa1', 'Centro', 'Mesa2', 'Centro', 'Mesa3', 'Centro', 'Mesa4', 'Centro', 'Home']
    print("Modo ruta segura: usando el Dummy 'Centro'.")
except Exception:
    ruta = ['Home', 'Mesa1', 'Mesa2', 'Mesa3', 'Mesa4', 'Home']
    print("Modo directo: no se encontró 'Centro', usando evasión frontal.")

# ---------------------------------------------------------
# 3. PARÁMETROS DEL ROBOT Y CONTROL
# ---------------------------------------------------------
R = 0.0975          # Radio de la rueda (m)
L = 0.381           # Distancia entre ruedas (m)
VEL_MAX = 2.0       # Velocidad angular máxima de las ruedas (rad/s)
DIST_META = 0.25    # Tolerancia para dar por alcanzada la mesa (m)
KP_ANG = 1.8        # Ganancia proporcional de giro
KP_LIN = 0.8        # Ganancia proporcional de avance
UMBRAL_OBS = 0.25   # Distancia (m) para detectar un obstáculo real al frente

def normalizar_angulo(angulo):
    return math.atan2(math.sin(angulo), math.cos(angulo))

def fijar_velocidades(v, w):
    """Convierte velocidad lineal (v) y angular (w) a velocidades de ruedas."""
    v_der = (2 * v + w * L) / (2 * R)
    v_izq = (2 * v - w * L) / (2 * R)
    # Limitar velocidad máxima
    v_der = max(min(v_der, VEL_MAX), -VEL_MAX)
    v_izq = max(min(v_izq, VEL_MAX), -VEL_MAX)
    sim.setJointTargetVelocity(motor_izq, v_izq)
    sim.setJointTargetVelocity(motor_der, v_der)

def leer_obstaculo():
    """Revisa solo los 4 sensores frontales y devuelve (hay_obstaculo, direccion_giro)."""
    min_izq = 10.0
    min_der = 10.0
    for idx, sensor in enumerate(sensores_frontales):
        res, dist, _, _, _ = sim.readProximitySensor(sensor)
        if res == 1 and dist < UMBRAL_OBS:
            # idx 0 y 1 son sensores 2 y 3 (izquierda); idx 2 y 3 son 4 y 5 (derecha)
            if idx < 2:
                min_izq = min(min_izq, dist)
            else:
                min_der = min(min_der, dist)

    if min_izq < UMBRAL_OBS or min_der < UMBRAL_OBS:
        # Si está más cerca a la izquierda, gira a la derecha (-1), si no a la izquierda (+1)
        return True, -1.0 if min_izq < min_der else 1.0
    return False, 0.0

# ---------------------------------------------------------
# 4. BUCLE PRINCIPAL DE NAVEGACIÓN Y REGISTRO CSV
# ---------------------------------------------------------
archivo_csv = 'registro_cafeteria.csv'
with open(archivo_csv, mode='w', newline='') as f:
    writer = csv.writer(f)
    writer.writerow(['Tiempo_s', 'Objetivo', 'X', 'Y', 'Theta_rad', 'Distancia_m', 'Estado'])

    t_inicio = sim.getSimulationTime()
    print("Iniciando recorrido...")

    for objetivo in ruta:
        target_handle = dummies[objetivo]
        target_pos = sim.getObjectPosition(target_handle, -1)
        tx, ty = target_pos[0], target_pos[1]
        print(f"-> Yendo hacia: {objetivo} ({tx:.2f}, {ty:.2f})")

        while True:
            pos = sim.getObjectPosition(robot, -1)
            ori = sim.getObjectOrientation(robot, -1)
            x, y, theta = pos[0], pos[1], ori[2]

            dx = tx - x
            dy = ty - y
            dist = math.hypot(dx, dy)
            t_actual = sim.getSimulationTime() - t_inicio

            # Verificar si ya llegó al punto
            if dist <= DIST_META:
                fijar_velocidades(0.0, 0.0)
                writer.writerow([f"{t_actual:.2f}", objetivo, f"{x:.3f}", f"{y:.3f}", f"{theta:.3f}", f"{dist:.3f}", "LLEGADA"])
                print(f"   Llegó a {objetivo}!")
                time.sleep(0.5)
                break

            # Evasión firme con sensores frontales
            obstaculo, dir_giro = leer_obstaculo()
            if obstaculo:
                v = 0.08
                w = 1.0 * dir_giro
                estado = "ESQUIVANDO"
                fijar_velocidades(v, w)
                writer.writerow([f"{t_actual:.2f}", objetivo, f"{x:.3f}", f"{y:.3f}", f"{theta:.3f}", f"{dist:.3f}", estado])
                time.sleep(0.35)  # Sostiene el giro un instante para evitar el tambaleo
                continue
            else:
                # Control proporcional normal hacia el Dummy
                ang_meta = math.atan2(dy, dx)
                error_ang = normalizar_angulo(ang_meta - theta)
                w = KP_ANG * error_ang
                v = min(KP_LIN * dist, 0.25)
                if abs(error_ang) > 0.5:
                    v *= 0.2
                estado = "NAVEGANDO"

            fijar_velocidades(v, w)
            writer.writerow([f"{t_actual:.2f}", objetivo, f"{x:.3f}", f"{y:.3f}", f"{theta:.3f}", f"{dist:.3f}", estado])
            time.sleep(0.05)

# Detener robot y finalizar
fijar_velocidades(0.0, 0.0)
print(f"Recorrido terminado. Datos guardados en '{archivo_csv}'.")