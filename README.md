# Navigation — paquete `amr_navigation`

Este paquete integra la navegación autónoma del MoMA (Cibersolutions) con ROS 2 Jazzy:

- **Mapeo:** SLAM con slam_toolbox.
- **Localización:** AMCL con el modelo de movimiento omnidireccional de Nav2 (`nav2_amcl::OmniMotionModel`).
- **Control:** MPPI holonómico.
- **Dock dummy:** se detecta con un AprilTag (36h11, leído con el módulo `cv2.aruco` de OpenCV).

Con estas piezas, la base mecanum navega sola dentro de un entorno que ya se mapeó antes.

El robot se localiza con AMCL a partir de dos fuentes:

- **`/scan_filtered`:** el LiDAR sin los puntos que caen sobre el propio brazo.
- **La odometría del MCU:** un EKF que corre en la Tlaloc y fusiona los encoders de las cuatro ruedas con el giroscopio de la IMU.

El controlador MPPI muestrea 1000 secuencias de velocidad, cada una con un horizonte de 2 s. Las evalúa con una función de costo que incluye:

- seguir el camino global;
- acercarse a la meta;
- evitar el costmap;
- respetar los límites;
- no girar sin necesidad.

El comando final es el promedio de las secuencias, pesado por su costo.

Los obstáculos en tiempo real salen de un costmap local de 3 × 3 m que se mueve con el robot.

Para las poses que deben ser repetibles (las mesas de la celda), la rutina de la celda (`amr_cell`) añade un acercamiento final con el LiDAR. Detalle en la sección 4.

---

## 1. Qué se entrega

### Problema que resuelve

El robot debe llevar piezas entre dos estaciones de la celda, INICIO y UR3, separadas unos 7 m. En cada una tiene que quedar lo bastante cerca y alineado con la mesa para que el brazo alcance la pieza. Además, no debe chocar ni perderse en pasillos con pocos rasgos.

Este paquete da el mapa, la localización, la planificación, el control y la seguridad de velocidad. La rutina de pick & place (`AMR_master/amr_cell`) lo usa como un servicio de "ve a esta pose".

### Qué puede hacer

- **Mapeo:** construir el mapa 2D del lugar con slam_toolbox y guardarlo.
- **Localización:** ubicarse sobre ese mapa con AMCL (de 300 a 2000 partículas) y aceptar una pose inicial desde RViz o desde `cell_teach localizar`.
- **Planificación:** calcular el camino global con SmacPlanner2D. La base es holonómica, así que no necesita restricciones de giro.
- **Control:** seguir el camino con MPPI `Omni`, que usa vx, vy y wz a 20 Hz.
- **Seguridad de velocidad:** limitar la velocidad y la aceleración (`velocity_smoother`) y frenar si el footprint va a chocar en menos de 1 s (`collision_monitor`).
- **Filtrado del brazo:** quitar del LiDAR los puntos que caen sobre el brazo, para que no aparezca como obstáculo pegado al robot.
- **Acople:** acoplarse a un dock dummy con un AprilTag (`opennav_docking`). Esto está validado solo en simulación (ver abajo).

### Qué no puede hacer (limitaciones medidas)

- **No navega sin mapa previo**, ni en lugares que cambian mucho respecto al mapa.
- **Solo ve obstáculos en el plano del LiDAR**, a 0.25 m del piso. Lo que está más bajo o más alto que ese plano no entra al costmap, porque la cámara no alimenta los costmaps.
- **Requiere la IMU.** Sin el giroscopio, el yaw de la odometría mecanum derivó de 85 a 130° en pocos metros (2 dic 2026), y con AMCL perdido el robot chocó.
- **Se pierde con la batería baja.** El 3 dic, con la batería a 21.6–22 V bajo carga, las llantas mecanum patinaron y AMCL perdió la pose en 3 traslados (2 de ellos de regreso a INICIO). En esos momentos, solo 19 %, 23 % y 38 % del scan coincidía con el mapa. El vigilante de la celda detuvo Nav2 en los tres casos y no hubo choque, pero hizo falta relocalizar a mano. Hay que cargar la batería a 25 V o más.
- **La pose final de Nav2 no basta para manipular.** La tolerancia de meta es de 7 cm / 5.7°, y además, al llegar, AMCL estaba de 6 a 16 cm de la pose que ve el LiDAR. Por eso la celda termina con el acercamiento por LiDAR.
- **El acople al dock solo está probado en Gazebo.** `home_dock` tiene la pose del mundo simulado; en el laboratorio hay que medirla y enseñar la zona CARGA. En la celda real, la batería BAJA o CRÍTICA solo manda el robot a la zona CARGA. Para acoplar hace falta `carga_dock_id: home_dock` en `amr_cell/config/optix.yaml`.

### Componentes de este paquete

| Tipo | Nombre | Qué hace |
|---|---|---|
| Nodo | `scan_self_filter` (`amr_navigation/scan_self_filter.py`) | `/scan` → `/scan_filtered`. Pone en NaN los puntos que caen dentro de cápsulas alrededor de cada eslabón del brazo y de la cámara, con un margen de 4 cm. Las cápsulas se toman de la TF |
| Nodo | `dock_detector` (`amr_navigation/dock_detector.py`) | Imagen RGB → AprilTag 36h11 id 0 → `detected_dock_pose`, en `odom` y en 2D. Solo procesa imágenes si alguien está suscrito, a 5 Hz como máximo |
| Nodo | `nav_mission_check` (`amr_navigation/mission_check.py`) | Recorrido de verificación: waypoints, acople y desacople. Con `/sim/odom` mide el error real de cada llegada |
| Módulo | `amr_navigation/tag_math.py` | Geometría del tag: pose del marcador → pose 2D del dock (sin ROS) |
| Launch | `launch/slam.launch.py` | `scan_self_filter` + slam_toolbox online async (mapeo) |
| Launch | `launch/localization.launch.py` | `scan_self_filter` + `map_server` + AMCL + lifecycle manager (`map:=`) |
| Launch | `launch/navigation.launch.py` | Servidores de Nav2 y `docking_server`, sin route_server ni RViz |
| Launch | `launch/sim_nav.launch.py` | Gazebo + MCU simulado + bridge + SLAM o AMCL + Nav2 + detector del dock |
| Config | `config/nav2_params.yaml` | AMCL omni, MPPI `Omni`, SmacPlanner2D, costmaps, `velocity_smoother`, `collision_monitor` y `docking_server` (`SimpleNonChargingDock`) |
| Config | `config/slam_mapping.yaml` | slam_toolbox para el RPLIDAR A1 (12 m, ~8 Hz) |
| Config | `config/dock_detector.yaml` | Tag del dock: 36h11, id 0, 10 cm |
| RViz | `rviz/nav.rviz` | Mapa, costmaps, plan, partículas y las herramientas 2D Pose Estimate y Goal Pose |
| Pruebas | `test/test_params.py`, `test_self_filter.py`, `test_tag_math.py` | 15 pruebas de parámetros, del filtro del brazo y de la geometría del tag |

### Componentes externos que usa

| Paquete (repo) | Qué aporta a la navegación |
|---|---|
| `amr_mqtt_bridge` (AMR_LLC) | `/odom` y la TF `odom → base_footprint` desde el EKF del MCU. Recibe `/cmd_vel` |
| `amr_bringup` (AMR_master) | `llc_bridge.launch.py` (broker + bridge + `robot_state_publisher`), `lidar.launch.py` (rplidar_ros) y la regla udev `/dev/rplidar` |
| `amr_description` (AMR_master) | URDF con todos los frames: base, LiDAR, IMU, brazo y cámara |
| `amr_cell` (AMR_master) | Cliente de Nav2 en la celda: relocalización con LiDAR, vigilante de localización y acercamiento final con LiDAR (`approach.py`) |
| `amr_gazebo` (AMR_master) | Gemelo digital para `sim_nav.launch.py` |
| `amr_odom` (AMR_localization) | El EKF en C que corre en el MCU |

### Hardware

| Componente | Uso en la navegación |
|---|---|
| RPLIDAR A1M8 (rev. 7, FW 1.29) | USB-serie a 115200 baud, modo Standard, 12 m. Va en x = 0.30 m, a 0.25 m del piso |
| 4 ruedas mecanum de 6", motores con encoder Omron E6B2-CWZ | 500 PPR × 4 = 2000 cuentas/rev en el eje de la rueda |
| 2 RoboClaw (direcciones 128 y 129) | PID de velocidad por rueda, en lazo cerrado con los encoders |
| Tlaloc (FRDM-A-S32K344, Zephyr) | Cinemática mecanum, saturación de ruedas, watchdog de comandos y EKF de odometría |
| IMU MPU-6050 (respaldo, solo gyro) o BNO080 | Giroscopio z para el EKF. Sin IMU no se debe navegar |
| Orbbec DaBai DCW en `arm_link_4` | Solo el detector del dock (brazo en `dock_view`) |
| NUC7i3 (2 núcleos / 4 hilos, 7.8 GB) | Ubuntu 24.04 + ROS 2 Jazzy: todo lo de este paquete |
| Batería LiPo 6S | Llena a 25.2 V. BAJA ≤ 21.0 V, CRÍTICA ≤ 19.8 V (umbrales de la celda) |

---

## 2. Arquitectura del sistema y por qué

### Flujo de datos

```mermaid
flowchart LR
  subgraph MCU["Tlaloc S32K344 (Zephyr)"]
    ENC["Encoders de rueda<br/>(vía RoboClaw)"] --> EKF["EKF<br/>x, y, θ, vx, vy, ω"]
    GYR["IMU: gyro z"] --> EKF
    KIN["Cinemática inversa mecanum<br/>saturación 7.7 rad/s<br/>watchdog valid_ms"] --> RC["2× RoboClaw<br/>PID de velocidad"]
  end

  subgraph NUC["NUC7i3 (ROS 2 Jazzy)"]
    BR["amr_mqtt_bridge"]
    RSP["robot_state_publisher"]
    LID["rplidar_ros"] -->|"/scan"| SSF["scan_self_filter"]
    RSP -->|"TF del brazo"| SSF
    SSF -->|"/scan_filtered"| LOC["amcl<br/>(o slam_toolbox)"]
    MAPS["map_server"] -->|"/map"| LOC
    SSF -->|"/scan_filtered"| CMAP["costmaps<br/>local 3×3 m y global"]
    SSF -->|"/scan_filtered"| CM["collision_monitor"]
    BT["bt_navigator"] -->|"compute_path_to_pose"| PL["planner_server<br/>SmacPlanner2D"]
    BT -->|"follow_path"| CT["controller_server<br/>MPPI Omni, 20 Hz"]
    CMAP --> PL
    CMAP --> CT
    PL -->|"/plan"| CT
    CT -->|"/cmd_vel_nav"| VS["velocity_smoother"]
    VS -->|"/cmd_vel_smoothed"| CM
    CM -->|"/cmd_vel"| BR
  end

  EKF -->|"MQTT llc/odom, 50 Hz"| BR
  BR -->|"/odom y TF odom→base_footprint"| LOC
  BR -->|"/joint_states"| RSP
  BR -->|"MQTT cmd/vel, 20 Hz<br/>QoS 0 + valid_ms"| KIN
  LOC -->|"TF map→odom"| BT
  CELL["amr_cell / optix_bridge<br/>(HMI de Optix)"] -->|"navigate_to_pose"| BT
  CELL -->|"/initialpose (relocalización)"| LOC
  RVIZ["RViz"] -->|"/goal_pose"| BT
  RVIZ -->|"/initialpose"| LOC
```

### Árbol de TF

```mermaid
flowchart TD
  MAP["map"] -->|"amcl o slam_toolbox"| ODOM["odom"]
  ODOM -->|"amr_mqtt_bridge (EKF del MCU), 50 Hz"| BF["base_footprint"]
  BF -->|"fija (radio de rueda 0.076 m)"| BL["base_link"]
  BL --> LASER["laser_link"]
  BL --> IMU["imu_link"]
  BL --> TRAY["tray_link"]
  BL --> WH["wheel_*_link (×4)"]
  BL --> ARMB["arm_base_link"]
  ARMB --> A1["arm_link_1 … arm_link_4"]
  A1 --> TOOL["tool0 → gripper_base_link → gripper_tcp"]
  A1 --> CAM["camera_mount_link → camera_link → camera_color_optical_frame"]
```

Quién publica cada parte:

- **`map → odom`:** AMCL, o slam_toolbox durante el mapeo.
- **`odom → base_footprint`:** el bridge, con la odometría del MCU.
- **Todo lo que cuelga de `base_link`:** `robot_state_publisher`, a partir de la URDF y de `/joint_states`.

Los frames no llevan `/` al inicio. El brazo cuelga de `base_link`, no de las ruedas.

### Grafo de cómputo

**Tópicos**

| Tópico | Tipo | Publica → consume | Tasa | QoS |
|---|---|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | `rplidar_ros` → `scan_self_filter` | ≈8 Hz (A1M8, modo Standard) | Por defecto del driver. El filtro se suscribe con SensorData (Best Effort), compatible con cualquier publicador |
| `/scan_filtered` | `sensor_msgs/LaserScan` | `scan_self_filter` → amcl, slam_toolbox, costmaps, `collision_monitor`, `optix_bridge` | La misma que `/scan` | SensorData: Best Effort, KeepLast 5 |
| `/odom` | `nav_msgs/Odometry` | bridge → `bt_navigator`, `velocity_smoother`, `optix_bridge` | 50 Hz | Reliable, KeepLast 10 |
| `/tf`, `/tf_static` | `tf2_msgs/TFMessage` | amcl, bridge, `robot_state_publisher` → todos | 50 Hz (odom) | Reliable / Transient Local (static) |
| `/map` | `nav_msgs/OccupancyGrid` | `map_server` → amcl, `global_costmap` | Una vez (latched) | Reliable + Transient Local |
| `/initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | RViz, `cell_teach`, `optix_bridge` → amcl | Por evento | Reliable |
| `/amcl_pose`, `/particle_cloud` | `PoseWithCovarianceStamped`, `nav2_msgs/ParticleCloud` | amcl → RViz | Tras cada actualización (cada 5 cm o 0.06 rad) | Reliable |
| `/goal_pose` | `geometry_msgs/PoseStamped` | RViz → `bt_navigator` | Por evento | Reliable |
| `/plan` | `nav_msgs/Path` | `planner_server` → `controller_server`, RViz | Al replanificar (1 Hz en el BT) | Reliable |
| `/local_costmap/costmap` | `nav_msgs/OccupancyGrid` | `controller_server` → RViz | Actualiza a 5 Hz, publica a 2 Hz | Reliable + Transient Local |
| `/global_costmap/costmap` | `nav_msgs/OccupancyGrid` | `planner_server` → RViz | 1 Hz | Reliable + Transient Local |
| `/cmd_vel_nav` → `/cmd_vel_smoothed` → `/cmd_vel` | `geometry_msgs/Twist` | controller → smoother → `collision_monitor` → bridge | 20 Hz | Reliable. El bridge usa KeepLast 1: solo importa el último comando |
| `/detected_dock_pose` | `geometry_msgs/PoseStamped` | `dock_detector` → `docking_server` | ≤5 Hz, solo con suscriptor | Reliable, KeepLast 10 |
| `/camera/color/image_raw`, `camera_info` | `sensor_msgs/Image`, `CameraInfo` | cámara → `dock_detector` | ~10 Hz | Best Effort, KeepLast 1 (solo la última imagen) |
| `/battery_state` | `sensor_msgs/BatteryState` | bridge → `optix_bridge` (decide ir a CARGA) | 1 Hz | Reliable + Transient Local |

**Acciones**

| Acción | Tipo | Servidor |
|---|---|---|
| `/navigate_to_pose`, `/navigate_through_poses` | `nav2_msgs/action/NavigateToPose`, `NavigateThroughPoses` | `bt_navigator` |
| `/compute_path_to_pose` | `nav2_msgs/action/ComputePathToPose` | `planner_server` |
| `/follow_path` | `nav2_msgs/action/FollowPath` | `controller_server` |
| `/smooth_path` | `nav2_msgs/action/SmoothPath` | `smoother_server` |
| `/spin`, `/backup`, `/drive_on_heading`, `/wait`, `/assisted_teleop` | `nav2_msgs/action/*` | `behavior_server` |
| `/follow_waypoints` | `nav2_msgs/action/FollowWaypoints` | `waypoint_follower` |
| `/dock_robot`, `/undock_robot` | `nav2_msgs/action/DockRobot`, `UndockRobot` | `docking_server` |

**Servicios que usa el sistema**

| Servicio | Para qué |
|---|---|
| `/global_costmap/clear_entirely_global_costmap`, `/local_costmap/clear_entirely_local_costmap` | `optix_bridge` limpia los costmaps antes de reenviar una meta fallida |
| `/lifecycle_manager_navigation/manage_nodes`, `/lifecycle_manager_localization/manage_nodes` | Arrancar y detener los servidores |
| `/reinitialize_global_localization`, `/request_nomotion_update` | AMCL (manual) |
| `/slam_toolbox/save_map`, `/slam_toolbox/serialize_map` | Guardar el mapa durante el SLAM |

**Mensajes propios.** `amr_navigation` no define `.msg`, `.srv` ni `.action`: usa solo los de Nav2 y los estándar. Los únicos mensajes propios del sistema que toca son estos, de `amr_interfaces`:

- `srv/ArmCommand`: `nav_mission_check` lo usa para llevar el brazo a `dock_view`.
- `msg/LlcStatus`: e-stop y fallas del MCU, que vigila la celda.

### Por qué está estructurado así

- **Qué corre en el MCU y qué en la NUC.**
  - **En la Tlaloc**, cada 10 ms y sin depender de la red: el PID de rueda, la cinemática mecanum, la saturación de ruedas, el EKF y el watchdog.
  - **En la NUC**: lo que necesita mapa, mucha CPU o sensores USB (AMCL, planificación, MPPI y LiDAR).

  Si la NUC o la red se traban, el MCU para las ruedas cuando vence el `valid_ms` del último comando (≤250 ms). En la prueba de M2, el emulador detenía la base en ≤300 ms al cortar `/cmd_vel`.
- **Ancho de banda y latencia en MQTT.** Al bajar al MCU solo viaja la consigna de velocidad (vx, vy, wz, `valid_ms` y `seq`), a 20 Hz y con QoS 0. Las velocidades de rueda nunca viajan por la red. QoS 0 es a propósito: una retransmisión QoS 1 entregaría velocidades viejas. Hacia arriba sube la odometría a 50 Hz, ya fusionada; no se mandan los encoders crudos.
- **La odometría se fusiona en el MCU y no en la NUC con `robot_localization`.** Así el EKF trabaja con muestras a tiempo, sin el jitter de MQTT y DDS. A la NUC llega un solo `/odom` coherente con la TF.
- **El costmap local va en `odom` y el global en `map`.** Cuando AMCL corrige `map → odom` con un salto, el costmap local y MPPI no brincan. El global sí sigue al mapa. La ventana local de 3 × 3 m a 5 cm/celda alcanza para el horizonte de MPPI: 0.7 m a 0.35 m/s.
- **Todo consume `/scan_filtered` y no `/scan`.** El brazo cruza el plano del LiDAR en `scan`, en pick y en place. Sin el filtro, SLAM, AMCL, los costmaps y el `collision_monitor` veían un obstáculo pegado al robot: "Start occupied" y MPPI frenado.
- **Cadena de velocidad en serie:** controller → smoother → `collision_monitor`. El último eslabón antes del bridge es la seguridad. Cualquier fuente de `cmd_vel_nav`, incluidas las recuperaciones del `behavior_server`, pasa por los límites de aceleración y por el freno por colisión. El `docking_server` publica `cmd_vel` directo y a baja velocidad (0.05 a 0.15 m/s).
- **QoS.**
  - **Sensores (`/scan_filtered`, imágenes):** Best Effort, porque es mejor perder un scan que atrasar la cola.
  - **`/odom` y `/cmd_vel`:** Reliable, porque Nav2 y el bridge se suscriben así. Un publicador Best Effort no les entregaría nada.
  - **`/map` y el estado (batería, `llc/status`):** Transient Local, para que un nodo que arranca tarde reciba el último valor.

### Límites de velocidad

La base es mecanum: cada rueda pide |vx| + |vy| + (Lx + Ly)|wz| en su superficie. El firmware satura cada rueda en 7.7 rad/s, lo que da unos 0.59 m/s en x o y puras y 1.77 rad/s de giro.

Nav2 se queda por debajo para no sacudir el brazo: 0.35 m/s en vx, 0.20 m/s en vy y 0.65 rad/s en wz, con aceleraciones de 0.5 / 0.5 / 1.0. Cada par de ejes al máximo cabe en las ruedas. Si se piden los tres a la vez, el firmware escala la consigna y conserva la dirección.

---

## 3. Justificación de las implementaciones

En navegación no hay redes neuronales. La precisión del detector (IR FP16 en la NCS1) se justifica en `AMR_master/amr_perception`.

### Mediciones reales

| Medición | Valor | Condiciones (fecha) |
|---|---|---|
| Ciclo de control de MPPI (meta: 20 Hz) | Avisos entre 15.8 y 19.5 Hz; de 4 a 7 Hz justo al abortar una meta | Robot real, stack completo con brazo, cámara, NCS y RViz (3 dic, 13:27) |
| Carga de la NUC | Load average 17.9 en 4 hilos; CPU 85 % us; RAM 3.07 / 7.8 GB | Stack completo + RViz, robot quieto; una muestra de `top` (2 dic, 21:25) |
| CPU por nodo (misma muestra de `top`, resolución ≈8 %) | `rviz2` 58 %, bridge 33 %, `scan_self_filter` 17 %, `bt_navigator` 17 %, `behavior_server` 17 %, amcl 8 %, `map_server` 8 % | Mismas condiciones |
| Error de AMCL al llegar, contra el ajuste LiDAR-mapa | INICIO: 9 de 11 llegadas necesitaron corregir de 6.1 a 16.3 cm (hasta 3°); en las otras 2 ya estaba a ≤5 cm. UR3: 7.6 y 8.9 cm (2 de 3 llegadas) | Robot real, cruzando ~7 m de pasillo (2 y 3 dic) |
| Coincidencia del scan con el mapa al llegar | Después de relocalizar: 86 a 97 %. Antes: 74–83 % en INICIO; 34 y 93 % en UR3 | Mismas llegadas |
| Pose final con el acercamiento por LiDAR | INICIO: 37.9–38.1 cm del borde (meta 37), −0.4 a −1.3°. UR3: 34.1 cm (meta 33), −0.3° | Robot real (3 dic, ciclos 1 y 2) |
| Tiempo de INICIO a UR3, con acercamiento | 79 s (14:04:36 → 14:05:55) | Ciclo 1 por el pasillo central (3 dic) |
| Pérdidas de localización detectadas | 3 (19 %, 23 % y 38 % de coincidencia). Nav2 detenido en 3 s, sin choque | Batería a 21.6–22 V bajo carga (3 dic) |
| Cómputo de MPPI por ciclo | 1000 × 40 = 40 000 estados, contra 2000 × 56 = 112 000 por defecto (36 %) | Cálculo a partir de `nav2_params.yaml` |

No se registró el tiempo de planificación de SmacPlanner2D. Al final de la sección 4 están los comandos para repetir y completar estas mediciones.

### Por qué cada elección

- **MPPI `Omni` y no DWB, Regulated Pure Pursuit ni Graceful.**
  - RPP y Graceful están pensados para bases diferenciales: no usan vy.
  - DWB muestrea velocidades constantes y le cuesta combinar traslación lateral y giro.
  - MPPI optimiza vx, vy y wz juntos con críticos de costmap.

  Para que quepa en la NUC7i3 (2 núcleos, con MoveIt y la cámara al mismo tiempo), se bajó de 2000 × 56 a 1000 × 40 muestras (36 % del cómputo). Aun así el ciclo cae a 16–19 Hz con RViz abierto, por eso la celda se corre con `rviz:=false`.

  El 3 dic se evaluó cambiar a Graceful porque el robot quedaba lejos y girado en UR3. En su lugar se agregó el acercamiento con LiDAR, que corrige justo ese error sin cambiar de controlador.
- **SmacPlanner2D y no NavFn ni Smac Hybrid-A\*.** La base es holonómica, así que Hybrid-A\* y State Lattice (restricciones de giro) sobran. Frente a NavFn, Smac 2D penaliza el costo del costmap (`cost_travel_multiplier`) y suaviza el camino internamente, lo que deja la ruta lejos de las mesas.
- **AMCL `OmniMotionModel` y no la localización de slam_toolbox.**
  - **Más barato que slam_toolbox:** AMCL con likelihood field y 90 haces cuesta 8 % de CPU en la muestra. La localización de slam_toolbox hace scan-matching continuo y consume más en una NUC ya saturada.
  - **Modela el deslizamiento lateral:** el modelo omni tiene `alpha5`, que se subió a 0.3 porque la mecanum patina más en y.
  - **Ruido de giro subido el 3 dic:** `alpha1–4` = 0.2 / 0.4 / 0.15 / 0.3. Con los valores anteriores, AMCL no alcanzaba la deriva de yaw sin IMU.
- **Relocalización con LiDAR y vigilante (en `amr_cell`).** AMCL llegó con 6 a 16 cm de error. La celda compara el scan con un campo de distancias del mapa, antes y después de cada meta.
  - **Si encuentra una pose mejor**, publica `/initialpose`.
  - **Si menos del 45 % del scan coincide durante 3 s**, cancela Nav2 antes de chocar.

  Con eso, el error tras relocalizar bajó a ≤5 cm y 2°, con 84–97 % de coincidencia.
- **Acercamiento final con LiDAR (en `amr_cell`) y no una tolerancia de meta más fina.**
  - **Con tolerancias finas** (yaw de 0.035 a 0.05 rad), Nav2 no terminaba de alinearse junto a la mesa de UR3 ("Failed to make progress"), porque la odometría patina en los últimos centímetros.
  - **Con 12 cm**, el robot quedaba lejos y el tablero de la celda tapaba la mesa.

  La solución:
  1. Nav2 deja el robot a 15 cm de la posición final.
  2. Se ajusta una recta al borde de la mesa con los puntos del LiDAR a la derecha del robot.
  3. Un control proporcional en vy y wz lo alinea y lo acerca.

  Resultado medido: ±1.1 cm y ≤1.3° del objetivo.
- **Inflación de 0.35 m con `cost_scaling_factor` 8.** Con más inflación, Nav2 no dejaba al robot acercarse a las mesas: el costo alto llegaba hasta la pose de llegada. Con 0.35 / 8, el costo cae rápido y el punto de espera queda libre.
- **`velocity_smoother` a 0.5 m/s² y sin zona muerta.**
  - Con 1.0 m/s², una llanta mecanum patinó al regresar y AMCL se corrió 37 cm.
  - Una zona muerta de [0.02, 0.02, 0.06] anulaba los ajustes cortos de MPPI: el robot no avanzaba y Nav2 giraba 90° de recuperación. Por eso es [0, 0, 0].
- **`PoseProgressChecker` (5 cm o 0.2 rad en 20 s) y no `SimpleProgressChecker` (0.3 m en 10 s).** Alinear el yaw en el lugar, junto a la mesa, ya no cuenta como "sin progreso".
- **`scan_self_filter` con cápsulas desde la TF y no un `laser_filters` de caja fija.** El brazo se mueve: una caja que lo cubra en todas las posturas taparía medio LiDAR. El filtro usa la última TF del brazo y no la del instante exacto del scan; esperar esa TF atrasaba el filtro, y con él a SLAM, ~1 s. Costo: 17 % de un núcleo en la muestra.
- **`dock_detector` con `cv2.aruco` y no `apriltag_ros`.** No agrega dependencias: OpenCV ya está por la percepción. Además se apaga solo cuando nadie pide la pose.
  - **Cola de 1:** con una cola de 5, el detector llegó a ir más de 5 s atrasado en la NUC cargada.
  - **5 Hz como máximo:** `docking_server` pide la pose a ~1 Hz, así que más tasa solo gastaría CPU.

---

## 4. Cómo funciona y cómo correrlo

### Flujo de ejecución, paso a paso

1. **Sensado.**
   - **LiDAR:** el RPLIDAR publica `/scan` (360°, 12 m, ≈8 Hz).
   - **Odometría:** en la Tlaloc, el EKF fusiona cada 10 ms los encoders de las cuatro ruedas con el gyro z de la IMU. La odometría sube por MQTT (`llc/odom`, 50 Hz) y el bridge la publica como `/odom` y como la TF `odom → base_footprint`.
   - **Brazo:** `/joint_states` → `robot_state_publisher` → TF del brazo.
2. **Preprocesamiento.** `scan_self_filter` toma la pose actual de cada eslabón desde la TF y pone en NaN los puntos del láser que caen dentro de su cápsula (más 4 cm). El resultado es `/scan_filtered`.
3. **Localización.** AMCL compara `/scan_filtered` con `/map` (likelihood field, 90 haces, 300 a 2000 partículas) y publica `map → odom`. La pose inicial se da con 2D Pose Estimate en RViz o con `cell_teach localizar`. Al mapear, slam_toolbox ocupa el lugar de AMCL.
4. **Meta.** RViz (Goal Pose) o la celda (`optix_bridge`, acción `navigate_to_pose`) le dan una pose a `bt_navigator`. El BT por defecto de Nav2 replanifica a 1 Hz. Si algo falla, recupera en este orden: limpia los costmaps, gira, espera y retrocede.
5. **Planificación global.** SmacPlanner2D busca el camino de menor costo sobre el costmap global (mapa estático + obstáculos del LiDAR + inflación de 0.35 m) y publica `/plan`.
6. **Control local.** A 20 Hz, MPPI hace lo siguiente:
   1. Muestrea 1000 secuencias de (vx, vy, wz) de 40 pasos (2 s) alrededor de la secuencia óptima anterior.
   2. Simula cada una con el modelo omni.
   3. Les pone costo con los críticos: colisión en el costmap local, distancia y orientación a la meta, apego al camino, límites de velocidad y giros innecesarios.
   4. Promedia las secuencias pesadas por `exp(-costo/temperatura)`.

   Manda el primer comando a `/cmd_vel_nav`.
7. **Suavizado y seguridad.**
   - **`velocity_smoother`:** limita la velocidad (0.35 / 0.20 / 0.65) y la aceleración (0.5 / 0.5 / 1.0).
   - **`collision_monitor`:** proyecta el footprint 1 s hacia adelante con `/scan_filtered` y frena si va a chocar.

   La salida es `/cmd_vel`.
8. **Actuación.** El bridge sostiene el último `/cmd_vel` 0.2 s y lo manda por MQTT (`cmd/vel`, 20 Hz, con `valid_ms`). El MCU hace la cinemática inversa mecanum, satura cada rueda en 7.7 rad/s y manda las velocidades a las RoboClaw, que cierran el PID con los encoders. Si dejan de llegar comandos, el watchdog para las ruedas.
9. **Llegada.**
   - **En Nav2:** la meta se da por cumplida a 7 cm y 0.10 rad.
   - **En la celda, además:**
     1. `optix_bridge` relocaliza con el LiDAR.
     2. Ejecuta el acercamiento final: ajusta una recta al borde de la mesa y se desliza de lado hasta 37 cm (INICIO) o 33 cm (UR3) del centro del robot, con tolerancias de ±1.2 cm y ±1.5°.
10. **Supervisión.** Durante toda la navegación, la celda vigila la coincidencia scan-mapa. Si baja de 45 % durante 3 s:
    1. Cancela Nav2.
    2. Relocaliza.
    3. Reenvía la meta. El número de intentos es el parámetro `recuperaciones`: 2 por defecto; en la presentación se usó 6.

    Si no encuentra la pose, detiene la rutina.

### Preparar el entorno (una vez)

Requisitos: Ubuntu 24.04 y ROS 2 Jazzy (`ros-jazzy-desktop`).

```bash
sudo apt install python3-vcstool python3-rosdep python3-colcon-common-extensions \
  ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox \
  ros-jazzy-opennav-docking ros-jazzy-rplidar-ros ros-jazzy-cv-bridge \
  ros-jazzy-teleop-twist-keyboard python3-opencv python3-numpy mosquitto

# Workspace con los 5 repos
mkdir -p ~/amr_ws/src && cd ~/amr_ws/src
git clone https://github.com/Omrover/AMR_master.git
vcs import < AMR_master/amr.repos
cd ~/amr_ws && rosdep update && rosdep install --from-paths src --ignore-src -r -y

# Regla udev del LiDAR (crea /dev/rplidar)
sudo cp ~/amr_ws/src/AMR_master/amr_bringup/config/udev/99-rplidar.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
```

### Compilar

```bash
cd ~/amr_ws
source /opt/ros/jazzy/setup.bash
# En la NUC del robot, también el overlay de la cámara Orbbec ANTES de compilar:
# colcon reescribe install/setup.bash solo con lo que estaba cargado al compilar.
source ~/orbbec_ws/install/setup.bash
colcon build --symlink-install --packages-up-to amr_navigation amr_bringup amr_mqtt_bridge
source ~/amr_ws/src/AMR_master/amr_bringup/config/amr.env   # Jazzy + install/ + ROS_DOMAIN_ID=3
```

Se usa `--packages-up-to` y no `--packages-select`: `amr_navigation` necesita `amr_interfaces`, y `sim_nav.launch.py` necesita `amr_gazebo`.

Pruebas:

```bash
colcon test --packages-select amr_navigation && colcon test-result --verbose
```

### Correr en simulación (sin robot)

```bash
ros2 launch amr_navigation sim_nav.launch.py                    # SLAM en el gemelo digital
ros2 run amr_navigation nav_mission_check --ros-args -p use_sim_time:=true
ros2 run nav2_map_server map_saver_cli -f ~/amr_ws/src/Navigation/amr_navigation/maps/warehouse \
    --ros-args -p use_sim_time:=true
ros2 launch amr_navigation sim_nav.launch.py mode:=amcl rviz:=true   # con el mapa guardado
```

### Correr en el robot real

Cada bloque va en su propia terminal, con `amr.env` cargado. Antes de empezar:

- El MCU tiene que reportar `faults: 0`.
- `/imu/data` tiene que llegar a ~90–100 Hz.

**1. Bridge del MCU y broker del robot:**

```bash
ros2 launch amr_bringup llc_bridge.launch.py broker:=real
# con teleop: ... cmd_vel_timeout:=0.6 (el autorepeat del teclado tarda ~0.5 s)
```

**2. LiDAR:**

```bash
ros2 launch amr_bringup lidar.launch.py
```

**3. Mapeo (una vez por lugar):**

```bash
ros2 launch amr_navigation slam.launch.py
ros2 run teleop_twist_keyboard teleop_twist_keyboard      # recorrer todo despacio
mkdir -p ~/maps && ros2 run nav2_map_server map_saver_cli -f ~/maps/final
# genera ~/maps/final.yaml y ~/maps/final.pgm
```

**4. Navegación con el mapa guardado.** Primero se cierra el SLAM.

```bash
ros2 launch amr_navigation localization.launch.py map:=$HOME/maps/final.yaml
ros2 launch amr_navigation navigation.launch.py
rviz2 -d $(ros2 pkg prefix amr_navigation)/share/amr_navigation/rviz/nav.rviz
```

**5. Pose inicial:** 2D Pose Estimate en RViz. Si el robot está en la marca de salida:

```bash
ros2 run amr_cell cell_teach localizar --pose 0 0 0
```

**6. Meta:** Goal Pose en RViz, o desde la terminal:

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 1.0, y: 0.0}, orientation: {w: 1.0}}}}"
```

La celda completa (bridge, LiDAR, cámara, localización, Nav2, brazo, percepción y Optix) se lanza con un solo comando. Ver `AMR_master/amr_cell`:

```bash
ros2 launch amr_cell celda_completa.launch.py brazo_simulado:=false celda:=optix rviz:=false
```

Si la celda avisa de "localización perdida", con el robot quieto:

```bash
ros2 run amr_cell cell_teach localizar --ventana 0.9 --grados 50
```

### Repetir las mediciones

```bash
ros2 topic hz /scan_filtered                 # tasa real del LiDAR
ros2 topic hz /odom                          # 50 Hz esperados
ros2 run tf2_ros tf2_monitor map base_footprint
top -b -n 3 -d 2 | grep -E "controller|planner|amcl|scan_self|bt_navi|smoother"
grep -h "Control loop missed" ~/.ros/log/*/nav2*.log | tail
```

### Dock dummy

- **Panel:** 0.6 m de alto, con un AprilTag 36h11 id 0 de 10 cm (14 cm con el margen blanco), centrado a 0.38 m. La imagen para imprimir está en `AMR_master/amr_gazebo/models/omr_dock/materials/textures/tag36h11_0.png`.
- **Postura `dock_view` del brazo:** q = [π, 0.056, 0.0, 0.0] rad (2026-11-27). Es la forma de `rest`, despegada:
  - el eslabón 2 queda apenas arriba de su tope;
  - el codo queda a ~90°;
  - el gripper queda colineal con l4 (q4 = 0) y horizontal.

  `camera_link` queda a 0.415 m del suelo y en x = 0.08 m (FK). Todo el brazo queda sobre el chasis, así que no choca con el panel.
- **Pose de acople:** 0.28 m antes de la cara del panel; el frente del robot queda a unos 4 cm. El staging está a 0.7 m.
- **En `nav2_params.yaml`:** `home_dock` usa la pose del mundo de simulación. En el laboratorio hay que medirla en el mapa: basta llevar el robot a mano a la posición de acople y leer `map → base_footprint`.
