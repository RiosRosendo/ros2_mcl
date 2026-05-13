# MCL PuzzleBot — Monte Carlo Localization en ROS 2 Humble

Implementación de localización 2D con filtro de partículas (MCL) para el robot diferencial **PuzzleBot MCR2** en Ignition Gazebo Fortress. El robot estima su posición dentro de un mapa conocido usando datos del LIDAR y odometría de encoders.

---

## Requisitos

- ROS 2 Humble
- Ignition Gazebo Fortress (`ros-humble-ros-gz-*`)
- Python 3.10+: `numpy`, `scipy`, `Pillow`
- `ros-humble-teleop-twist-keyboard` (para mover el robot manualmente)

---

## Estructura del workspace

```
ros2_mcl/
├── src/
│   ├── puzzlebot_description/      # URDF, meshes, mundos Gazebo, launch de simulación
│   ├── puzzlebot_controller/       # Controlador diferencial + odometría
│   ├── puzzlebot_bringup/          # Launch maestro (Gazebo + controladores)
│   └── puzzlebot_localization/     # Nodo MCL + mapa + visualización LIDAR
└── README.md
```

### Paquetes

| Paquete | Tipo | Rol principal |
|---|---|---|
| `puzzlebot_description` | ament_cmake | URDF del robot, mundo Gazebo (`obstacles.world`), launch de Gazebo |
| `puzzlebot_controller` | ament_python | Controlador diferencial; publica `/wr`, `/wl` y TF `odom→base_footprint` |
| `puzzlebot_bringup` | ament_cmake | Orquesta el lanzamiento de Gazebo + controladores ros2_control |
| `puzzlebot_localization` | ament_python | Algoritmo MCL, mapa de ocupación, visualización de rayos LIDAR |

---

## Instalación y compilación

```bash
cd ~/ros2_mcl
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

---

## Cómo ejecutar

### Terminal 1 — Sistema completo

```bash
cd ~/ros2_mcl
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 launch puzzlebot_localization mcl.launch.py
```

Esto lanza en orden: Ignition Gazebo → PuzzleBot → controladores → nodo MCL → rayos LIDAR → RViz2

### Terminal 2 — Mover el robot

```bash
source /opt/ros/humble/setup.bash && source ~/ros2_mcl/install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args --remap cmd_vel:=/cmd_vel
```

| Tecla | Acción |
|---|---|
| `i` | Avanzar |
| `j` | Girar izquierda |
| `l` | Girar derecha |
| `k` | Frenar |
| `,` | Retroceder |

### Terminal 3 — Verificar tópicos (opcional)

```bash
source /opt/ros/humble/setup.bash && source ~/ros2_mcl/install/setup.bash
ros2 topic hz /scan          # debe ser ~10 Hz
ros2 topic hz /wr            # debe ser ~100 Hz
ros2 topic hz /particles     # debe ser ~5 Hz
ros2 topic echo /mcl_pose    # pose estimada en frame 'map'
ros2 run tf2_tools view_frames  # verifica la cadena TF completa
```

---

## Arquitectura del sistema

### Nodos en ejecución

| Nodo | Paquete | Función |
|---|---|---|
| `mcl_node` | `puzzlebot_localization` | Filtro de partículas MCL completo |
| `simple_controller` | `puzzlebot_controller` | Controlador diferencial + odometría + TF |
| `lidar_ray_marker` | `puzzlebot_localization` | Visualización de rayos LIDAR en RViz |
| `robot_state_publisher` | ROS 2 | URDF → TF estático del robot |
| `gz_ros2_bridge` | `ros_gz_bridge` | Puente Ignition Gazebo → ROS 2 |

### Flujo de datos

```
Ignition Gazebo
  └─ gpu_lidar ──ros_gz_bridge──► /scan         (LaserScan, 10 Hz)
  └─ joint_states ─────────────► /joint_states

simple_controller
  └─ /joint_states ──► /wr              (Float32, ~100 Hz)
                   ──► /wl              (Float32, ~100 Hz)
                   ──► TF: odom → base_footprint

mcl_node
  └─ /scan + /wr + /wl
       ──► /particles   (PoseArray,   5 Hz)   nube de partículas
       ──► /mcl_pose    (PoseStamped, 10 Hz)  pose estimada
       ──► TF: map → odom                     corrección de localización

lidar_ray_marker
  └─ /scan ──► /lidar_rays  (Marker LINE_LIST, verde en RViz)
```

### Cadena TF

```
map ──► odom ──► base_footprint ──► ... ──► lidar_link
 ▲        ▲
 │        └── simple_controller (odometría)
 └────────── mcl_node (localización)
```

---

## Algoritmo MCL

Por cada lectura de `/scan` (10 Hz):

```
1. score_particles()      ← modelo de sensor: puntúa todas las N partículas
2. estimate_pose()        ← media ponderada por exp(score) → /mcl_pose + TF map→odom
3. propagate_particles()  ← SUS resampling + modelo de movimiento (unicycle)
4. Inyectar 5% aleatorios ← previene colapso de la nube
```

### Modelo de sensor

Para cada rayo LIDAR subsampled (1 de cada 5, ~72 rayos):

- **Endpoint likelihood**: proyecta el punto de impacto en el mapa y consulta el campo de distancia EDT (alto = cerca de una pared conocida).
- **Range comparison**: Gaussiana sobre `(r_medido − r_esperado)` con σ = 0.1 m. `r_esperado` se obtiene por ray marching vectorizado en el mapa conocido.
- **Score por rayo**: `p = p_endpoint × p_range` → log-verosimilitud acumulada.
- El LIDAR está desplazado 0.05 m adelante del `base_link` — compensado en el cálculo.

### Resampling (Stochastic Universal Sampling)

```
pesos w = exp(score − max_score)    # log-verosimilitud → probabilidad
N punteros igualmente espaciados sobre la rueda de pesos
→ partículas de alto peso se duplican; las de bajo peso desaparecen
```

### Modelo de movimiento (unicycle)

```
theta_new = theta + delta_theta
x_new     = x + delta_s × cos(theta + delta_theta/2)
y_new     = y + delta_s × sin(theta + delta_theta/2)
```

`delta_s` y `delta_theta` se acumulan a 20 Hz desde `/wr` y `/wl`.

### TF map → odom

```
T_map_odom = T_map_base × inv(T_odom_base)
```

Permite que RViz y otros nodos vean al robot alineado con el mapa conocido.

---

## Mapa del entorno

Archivo: `puzzlebot_description/worlds/obstacles.world`

Habitación de **10 × 10 m** centrada en el origen con los siguientes obstáculos:

| Obstáculo | Posición | Tamaño / forma |
|---|---|---|
| Paredes exteriores | ±5 m en X e Y | 0.2 m de grosor |
| `box_1` | (2, 2) | Cubo 0.5 × 0.5 m |
| `box_2` | (−2, −1) | Cubo 0.6 × 0.6 m, rotado 45° |
| `cylinder_1` | (−1, 3) | Cilindro radio = 0.3 m |
| `wall_internal` | (1, −2) | Pared 3 × 0.15 m, rotada 0.3 rad |

El mapa se genera programáticamente en `map_utils.py` (sin archivo `.pgm` externo):
- **500 × 500 px** a **0.02 m/px** → cubre 10 × 10 m
- `build_likelihood_field()`: campo gaussiano EDT con σ = 0.2 m

---

## Parámetros configurables

```bash
ros2 launch puzzlebot_localization mcl.launch.py \
  n_particles:=500         # más partículas = más preciso, más lento
  sigma_xy:=0.002          # ruido de posición (m) en la propagación
  sigma_theta:=0.005       # ruido angular (rad) en la propagación
  sigma_field_m:=0.2       # ancho gaussiano del likelihood field
  ray_step:=5              # usar 1 de cada 5 rayos (72 de 360)
  startup_skip_scans:=20   # scans a ignorar al arranque
```

---

## Lo que se ve en RViz

| Display | Tópico | Frame | Descripción |
|---|---|---|---|
| Map | `/map` | `map` | Mapa de ocupación 10 × 10 m |
| PoseArray | `/particles` | `map` | Flechas rojas — nube de partículas |
| PoseStamped | `/mcl_pose` | `map` | Flecha verde — pose estimada |
| MarkerArray | `/lidar_rays` | `lidar_link` | Rayos LIDAR verdes |
| RobotModel | — | TF | Modelo 3D del robot |

**Secuencia esperada:**

1. **Inicio** (~2 s): flechas dispersas por todo el mapa
2. **Al mover el robot**: las flechas se agrupan progresivamente
3. **Convergido**: nube concentrada sobre la posición real del robot
