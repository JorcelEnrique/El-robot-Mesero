import time
import math
import csv
import threading
import tkinter as tk
from tkinter import ttk, messagebox
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

# ---------------------------------------------------------
# 1. PARÁMETROS DEL ROBOT Y CONTROL
# ---------------------------------------------------------
R = 0.0975          # Radio de la rueda (m)
L = 0.381           # Distancia entre ruedas (m)
VEL_MAX = 2.0       # Velocidad angular máxima de las ruedas (rad/s)
DIST_META = 0.25    # Tolerancia para dar por alcanzada la mesa (m)
KP_ANG = 1.8        # Ganancia proporcional de giro
KP_LIN = 0.8        # Ganancia proporcional de avance
UMBRAL_OBS = 0.25   # Distancia (m) para detectar obstáculo al frente
ARCHIVO_CSV = 'registro_cafeteria.csv'

# Variables globales de control
sim = None
robot = None
motor_izq = None
motor_der = None
sensores_frontales = []
dummies = {}
en_movimiento = False
detener_actual = False
t_inicio = 0.0

# ---------------------------------------------------------
# 2. FUNCIONES DE CONTROL Y COPPELIASIM
# ---------------------------------------------------------
def normalizar_angulo(angulo):
    return math.atan2(math.sin(angulo), math.cos(angulo))

def fijar_velocidades(v, w):
    v_der = (2 * v + w * L) / (2 * R)
    v_izq = (2 * v - w * L) / (2 * R)
    v_der = max(min(v_der, VEL_MAX), -VEL_MAX)
    v_izq = max(min(v_izq, VEL_MAX), -VEL_MAX)
    sim.setJointTargetVelocity(motor_izq, v_izq)
    sim.setJointTargetVelocity(motor_der, v_der)

def leer_obstaculo():
    min_izq = 10.0
    min_der = 10.0
    for idx, sensor in enumerate(sensores_frontales):
        res, dist, _, _, _ = sim.readProximitySensor(sensor)
        if res == 1 and dist < UMBRAL_OBS:
            if idx < 2:
                min_izq = min(min_izq, dist)
            else:
                min_der = min(min_der, dist)
    if min_izq < UMBRAL_OBS or min_der < UMBRAL_OBS:
        return True, -1.0 if min_izq < min_der else 1.0
    return False, 0.0

def conectar_coppeliasim():
    global sim, robot, motor_izq, motor_der, sensores_frontales, dummies, t_inicio
    try:
        client = RemoteAPIClient()
        sim = client.require('sim')
        sim.stopSimulation()
        time.sleep(0.5)
        sim.startSimulation()

        robot = sim.getObject('/PioneerP3DX')
        motor_izq = sim.getObject('/PioneerP3DX/leftMotor')
        motor_der = sim.getObject('/PioneerP3DX/rightMotor')

        sensores_frontales = [sim.getObject(f'/PioneerP3DX/ultrasonicSensor[{i}]') for i in range(2, 6)]
        for nombre in ['Home', 'Mesa1', 'Mesa2', 'Mesa3', 'Mesa4']:
            dummies[nombre] = sim.getObject(f'/{nombre}')

        # Inicializar archivo CSV con encabezados
        with open(ARCHIVO_CSV, mode='w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(['Tiempo_s', 'Objetivo', 'X', 'Y', 'Theta_rad', 'Distancia_m', 'Estado'])

        t_inicio = sim.getSimulationTime()
        lbl_estado.config(text="Estado: Conectado y listo", fg="#2e7d32")
    except Exception as e:
        messagebox.showerror("Error de conexión", f"No se pudo conectar con CoppeliaSim.\nVerifica que la escena esté abierta.\n\nDetalle: {e}")

def navegar_a(objetivo):
    global en_movimiento, detener_actual
    if sim is None:
        messagebox.showwarning("Sin conexión", "Primero abre CoppeliaSim y reinicia el programa.")
        return

    en_movimiento = True
    detener_actual = False
    lbl_estado.config(text=f"Estado: Yendo hacia {objetivo}...", fg="#1565c0")

    target_handle = dummies[objetivo]
    target_pos = sim.getObjectPosition(target_handle, -1)
    tx, ty = target_pos[0], target_pos[1]

    with open(ARCHIVO_CSV, mode='a', newline='') as f:
        writer = csv.writer(f)
        while not detener_actual:
            pos = sim.getObjectPosition(robot, -1)
            ori = sim.getObjectOrientation(robot, -1)
            x, y, theta = pos[0], pos[1], ori[2]

            dx = tx - x
            dy = ty - y
            dist = math.hypot(dx, dy)
            t_actual = sim.getSimulationTime() - t_inicio

            if dist <= DIST_META:
                fijar_velocidades(0.0, 0.0)
                writer.writerow([f"{t_actual:.2f}", objetivo, f"{x:.3f}", f"{y:.3f}", f"{theta:.3f}", f"{dist:.3f}", "LLEGADA"])
                lbl_estado.config(text=f"Estado: ¡Llegó a {objetivo}!", fg="#2e7d32")
                break

            obstaculo, dir_giro = leer_obstaculo()
            if obstaculo:
                v, w = 0.08, 1.0 * dir_giro
                estado = "ESQUIVANDO"
                fijar_velocidades(v, w)
                writer.writerow([f"{t_actual:.2f}", objetivo, f"{x:.3f}", f"{y:.3f}", f"{theta:.3f}", f"{dist:.3f}", estado])
                time.sleep(0.35)
                continue
            else:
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

    if detener_actual:
        fijar_velocidades(0.0, 0.0)
        lbl_estado.config(text="Estado: Robot detenido manualmente", fg="#c62828")
    en_movimiento = False

def enviar_pedido(objetivo):
    global detener_actual
    if en_movimiento:
        detener_actual = True
        time.sleep(0.1)
    # Ejecuta el movimiento en segundo plano para no congelar la ventana
    hilo = threading.Thread(target=navegar_a, args=(objetivo,), daemon=True)
    hilo.start()

def detener_robot():
    global detener_actual
    detener_actual = True
    if sim is not None:
        fijar_velocidades(0.0, 0.0)

def al_cerrar():
    detener_robot()
    ventana.destroy()

# ---------------------------------------------------------
# 3. INTERFAZ GRÁFICA (TKINTER)
# ---------------------------------------------------------
ventana = tk.Tk()
ventana.title("Panel de Pedidos - Robot Mesero")
ventana.geometry("360x420")
ventana.resizable(False, False)
ventana.configure(bg="#f5f5f5")

# Título
lbl_titulo = tk.Label(ventana, text="Cafetería Robot Mesero", font=("Segoe UI", 16, "bold"), bg="#f5f5f5", fg="#212121")
lbl_titulo.pack(pady=(18, 4))

lbl_sub = tk.Label(ventana, text="Selecciona el destino del Pioneer P3DX", font=("Segoe UI", 10), bg="#f5f5f5", fg="#616161")
lbl_sub.pack(pady=(0, 15))

# Botones de las mesas
frame_botones = tk.Frame(ventana, bg="#f5f5f5")
frame_botones.pack(pady=5)

estilo_btn = {"font": ("Segoe UI", 11, "bold"), "width": 22, "pady": 6, "bd": 0, "cursor": "hand2"}

for mesa in ["Mesa1", "Mesa2", "Mesa3", "Mesa4"]:
    btn = tk.Button(
        frame_botones,
        text=f"Enviar pedido a {mesa}",
        bg="#1976d2",
        fg="white",
        activebackground="#1565c0",
        activeforeground="white",
        command=lambda m=mesa: enviar_pedido(m),
        **estilo_btn
    )
    btn.pack(pady=5)

btn_home = tk.Button(
    frame_botones,
    text="Regresar a Home",
    bg="#388e3c",
    fg="white",
    activebackground="#2e7d32",
    activeforeground="white",
    command=lambda: enviar_pedido("Home"),
    **estilo_btn
)
btn_home.pack(pady=(10, 5))

btn_stop = tk.Button(
    frame_botones,
    text="Detener Robot",
    bg="#d32f2f",
    fg="white",
    activebackground="#c62828",
    activeforeground="white",
    command=detener_robot,
    **estilo_btn
)
btn_stop.pack(pady=5)

# Barra de estado
lbl_estado = tk.Label(ventana, text="Estado: Conectando...", font=("Segoe UI", 10, "bold"), bg="#f5f5f5", fg="#f57c00")
lbl_estado.pack(pady=(15, 5))

ventana.protocol("WM_DELETE_WINDOW", al_cerrar)

# Conectar con CoppeliaSim apenas se abra la ventana
ventana.after(200, conectar_coppeliasim)
ventana.mainloop()