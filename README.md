# El robot Mesero
# Cafetería Robot Mesero (AutoCAD + CoppeliaSim + Python)

Sistema de simulación y control automatizado para un robot mesero (**Pioneer P3DX**) en un entorno de cafetería (8m × 6m), con navegación autónoma, evasión de obstáculos, interfaz gráfica de pedidos y registro de trayectorias.

Herramientas utilizadas
* AutoCAD: Modelado 3D de la estructura de la cafetería.
* CoppeliaSim: Simulación física, manejo de colisiones con primitivas estáticas (`Cuboid`) y sensores ultrasónicos.
* Python (ZMQ Remote API): Control proporcional de navegación hacia waypoints (`Home`, `Mesa1`–`Mesa4`) y evasión frontal.
* Tkinter: Interfaz gráfica en tiempo real para enviar pedidos a cada mesa.
* CSV: Registro de telemetría y trayectorias (`registro_cafeteria.csv`).

Cómo ejecutarlo
1. Abrir la escena `cafeteria_robot.ttt` en **CoppeliaSim**.
2. Instalar el cliente remoto de CoppeliaSim en Python:
   ```bash
   pip install coppeliasim-zmqremoteapi-client
y dale play
