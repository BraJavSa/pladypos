# PlaDyPos: guía de uso en la pileta

Tres máquinas conectadas por Zenoh:

| Máquina | Qué corre |
|---|---|
| Servidor de cámaras `rawfie` (`10.250.253.1` / `10.0.10.218`) | `start_all_cameras.launch.py`: cámara `0354`, pose AprilTag (`/usv5/visual_odom`), fusión cámara–IMU (`/usv5/odometry/filtered`) y el router Zenoh en el puerto `7447` |
| Barco `usv5` (`10.0.10.35`) | `core.launch.py` (Arduino, IMU) y el controlador |
| Laptop (GCS) | joystick y RViz |

## Paso a paso

**1. Laptop: conectar Zenoh a `rawfie`**
```bash
ros2 run pladypos start_zenoh_gcs.sh
```

**2. Barco: core** (`ssh usv5`)
```bash
ros2 launch pladypos core.launch.py
```

**3. Barco: conectar Zenoh a `rawfie`** (otra terminal, `ssh usv5`)
```bash
ros2 run pladypos start_zenoh_usv.sh
```

**4. Laptop: RViz y joystick**
```bash
ros2 launch pladypos gcs.launch.py
ros2 launch pladypos teleop.launch.py
```
Lleva el barco con el joystick al punto de inicio. Para ver la pileta y la referencia en RViz, lanza también
`ros2 launch experimental_tools pool_boundary.launch.py` (paquete local, no forma parte de `pladypos`).

**5. Barco: controlador de ejemplo** (`ssh usv5`)

Detén `teleop.launch.py` en la laptop y lanza:
```bash
ros2 launch pladypos control_example.launch.py
```
Con `Ctrl + C` los motores quedan en neutro (`1500 us`) y se guarda el CSV de la prueba.

Para ver en vivo los errores y las acciones de control, en la laptop:
```bash
ros2 run pladypos gcs_error_control_plotter.py
```

## Servidor `rawfie`

Para actualizar los nodos del servidor y reiniciar la cámara `.204` desde la laptop:
```bash
./scripts/deploy_to_server.sh
```
Si reinician `rawfie`, basta con entrar por `ssh rawfie` y ejecutar:
```bash
cd ~/ros2-camera-test && ./204-start.bash
```
