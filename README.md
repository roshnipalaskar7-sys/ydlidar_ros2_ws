# Autonomous Indoor Maze-Navigating Drone (GPS-Denied)

A ROS 2 Humble and ArduPilot-based autonomous indoor UAV navigation pipeline designed for **GPS-denied environments and indoor mazes**. Horizontal positioning (`X, Y, Yaw`) is computed onboard using a **2D LiDAR (YDLIDAR G2)** with `slam_toolbox`, altitude (`Z`) is measured directly by a **1D ToF Rangefinder (Benewake TF-Luna)**, and reactive obstacle avoidance is executed in `GUIDED` mode via MAVROS velocity commands.

---

## Table of Contents
- [System Architecture Flowchart](#system-architecture-flowchart)
- [Coordinate Frame & EKF3 Fusion](#coordinate-frame--ekf3-fusion)
- [Hardware & Software Stack](#hardware--software-stack)
- [Suggested Repository Structure](#suggested-repository-structure)
- [ArduPilot (Mission Planner) Configuration](#ardupilot-mission-planner-configuration)
- [ROS 2 Configuration (`g2_slam_params.yaml`)](#ros-2-configuration-g2_slam_paramsyaml)
- [Reactive Maze Navigation Flowchart](#reactive-maze-navigation-flowchart)
- [Running the Pipeline](#running-the-pipeline)
- [Verification & Pre-Flight Checklist](#verification--pre-flight-checklist)
- [Troubleshooting](#troubleshooting)

---

## System Architecture Flowchart

```mermaid
flowchart TD
    subgraph SENSORS["Onboard Sensors"]
        L2D["YDLIDAR G2 (2D, 360° LiDAR)<br/>12 m Range"]
        L1D["Benewake TF-Luna (1D LiDAR)<br/>0.2 m – 8.0 m"]
    end

    subgraph JETSON["NVIDIA Jetson Orin Nano (Ubuntu 22.04 | ROS 2 Humble)"]
        DRV["ydlidar_ros2_driver"]
        TF_STATIC["static_transform_publisher<br/>odom → base_link → laser_frame"]
        SLAM["slam_toolbox<br/>(online_async_launch.py)"]
        POSE["pose_to_cube.py<br/>ENU → NED Bridge (~20 Hz)"]
        AVOID["maze_avoidance.py<br/>(Reactive Sector Avoidance)"]
        MAVROS["MAVROS (apm.launch)"]
        RVIZ["RViz2 (g2_map.rviz)<br/>15 m × 15 m Grid"]
    end

    subgraph FCU["CubePilot CubeOrange+ (ArduPilot)"]
        EKF3["EKF3 Sensor Fusion"]
        RNG["RangeFinder1 Driver<br/>(UART / Serial)"]
        CTRL["GUIDED Mode Velocity Controller"]
    end

    GCS["Mission Planner (GCS)<br/>MAVLink Inspector"]

    L2D --> DRV
    DRV -->|"/scan (LaserScan)"| SLAM
    DRV -->|"/scan (LaserScan)"| AVOID
    DRV -->|"/scan"| RVIZ
    TF_STATIC --> SLAM

    SLAM -->|"/map (OccupancyGrid)"| RVIZ
    SLAM -->|"TF: map → base_link"| POSE

    POSE -->|"/mavros/vision_pose/pose"| MAVROS
    AVOID -->|"/mavros/setpoint_velocity/cmd_vel_unstamped"| MAVROS

    MAVROS -->|"VISION_POSITION_ESTIMATE (#102)"| EKF3
    MAVROS -->|"SET_POSITION_TARGET_LOCAL_NED"| CTRL

    L1D -->|"Direct Serial (115200 baud)"| RNG
    RNG -->|"Z Altitude (rangefinder1)"| EKF3

    EKF3 --> CTRL
    EKF3 --> GCS
```

---

## Coordinate Frame & EKF3 Fusion

| Axis / Function | Hardware | Software Pipeline | ArduPilot EKF3 Source |
| :--- | :--- | :--- | :--- |
| **X, Y Position & Yaw** | YDLIDAR G2 (2D, 360°) | `ydlidar_ros2_driver` → `slam_toolbox` → `pose_to_cube.py` → `/mavros/vision_pose/pose` | `ExternalNav` (`EK3_SRC1_POSXY = 6`, `EK3_SRC1_YAW = 6`) |
| **Z Altitude** | Benewake TF-Luna (1D LiDAR) | Wired directly to CubeOrange+ UART/Serial | `RangeFinder` (`EK3_SRC1_POSZ = 2`) |
| **Obstacle Avoidance** | YDLIDAR G2 (`/scan`) | `maze_avoidance.py` → `/mavros/setpoint_velocity/cmd_vel_unstamped` | `GUIDED` mode velocity commands |

> **ENU → NED Conversion:** ROS 2 operates in **ENU** (East-North-Up) while ArduPilot operates in **NED** (North-East-Down). `pose_to_cube.py` swaps `X` and `Y` and negates `Z`:
> ```text
> ROS ENU  ->  x =  0.350, y = -0.130, z =  0.00
> CUBE NED ->  x = -0.130, y =  0.350, z = -0.00
> ```
> Because `EK3_SRC1_POSZ = 2`, ArduPilot uses the TF-Luna (`rangefinder1`) exclusively for altitude and ignores the `z = 0.0` field in `VISION_POSITION_ESTIMATE`.

---

## Hardware & Software Stack

* **Companion Computer:** NVIDIA Jetson Orin Nano Developer Kit (Ubuntu 22.04, `aarch64`, ROS 2 Humble, CycloneDDS)
* **Flight Controller:** CubePilot CubeOrange+ running ArduPilot
* **2D LiDAR:** YDLIDAR G2 (360° scan, 0.10 m – 12.0 m range)
* **1D Altitude LiDAR:** Benewake TF-Luna (0.2 m – 8.0 m range, UART 115200 baud)
* **Software / Packages:** `ydlidar_ros2_driver`, `slam_toolbox`, `mavros`, `tf2_ros`, `rviz2`, Python 3, Mission Planner

---

## Suggested Repository Structure

```text
autonomous-maze-drone/
├── README.md
├── config/
│   ├── g2_slam_params.yaml      # slam_toolbox configuration for YDLIDAR G2
│   └── g2_map.rviz              # RViz2 layout with 15 m x 15 m grid
└── scripts/
    ├── pose_to_cube.py          # TF (map -> base_link) to /mavros/vision_pose/pose bridge
    └── maze_avoidance.py        # Reactive sector-based obstacle avoidance & maze navigator
```

---

## ArduPilot (Mission Planner) Configuration

Open Mission Planner → **Config → Full Parameter List**, set the parameters below, click **Write Params**, and **reboot** the CubeOrange+.

### 1. TF-Luna Rangefinder (Wired Directly to CubeOrange+)
*(Replace `SERIALx` with the port you wired the TF-Luna to, e.g., `SERIAL2` for `TELEM2` or `SERIAL4` for `GPS2`.)*

| Parameter | Value | Description |
| :--- | :---: | :--- |
| `SERIALx_PROTOCOL` | `9` | Rangefinder protocol |
| `SERIALx_BAUD` | `115` | 115200 baud (TF-Luna default) |
| `RNGFND1_TYPE` | `20` | Benewake TFminiPlus / TF-Luna Serial |
| `RNGFND1_MIN_CM` | `20` | Minimum valid distance (0.2 m) |
| `RNGFND1_MAX_CM` | `800` | Maximum valid distance (8.0 m) |
| `RNGFND1_ORIENT` | `25` | Downward facing |

### 2. EKF3 Indoor Sensor Fusion (GPS-Denied)

| Parameter | Value | Description |
| :--- | :---: | :--- |
| `GPS_TYPE` | `0` | Disable GPS for indoor flight |
| `VISO_TYPE` | `1` | MAVLink Vision Position |
| `EK3_SRC1_POSXY` | `6` | ExternalNav (YDLIDAR G2 via MAVROS) |
| `EK3_SRC1_POSZ` | `2` | RangeFinder (TF-Luna) |
| `EK3_SRC1_YAW` | `6` | ExternalNav |

---

## ROS 2 Configuration (`g2_slam_params.yaml`)

Save this configuration as `~/g2_slam_params.yaml` on the Jetson Orin Nano:

```yaml
slam_toolbox:
  ros__parameters:
    odom_frame: odom
    map_frame: map
    base_frame: base_link
    scan_topic: /scan
    use_map_saver: true
    mode: mapping
    resolution: 0.05
    min_laser_range: 0.15
    max_laser_range: 12.0
    minimum_travel_distance: 0.0
    minimum_travel_heading: 0.0
    minimum_time_interval: 0.2
    throttle_scans: 1
    map_update_interval: 1.0
    transform_publish_period: 0.05
    transform_timeout: 1.0
    tf_buffer_duration: 60.0
    do_loop_closing: true
    use_scan_matching: true
    use_scan_barycenter: true
```

---

## Reactive Maze Navigation Flowchart

`maze_avoidance.py` divides the 360° `/scan` into **Front** (`-30°` to `+30°`), **Left** (`+30°` to `+110°`), and **Right** (`-110°` to `-30°`) sectors and publishes velocity commands to `/mavros/setpoint_velocity/cmd_vel_unstamped`:

```mermaid
flowchart TD
    A["Receive /scan<br/>(BEST_EFFORT QoS)"] --> B["Compute min valid distance<br/>Front (-30°..+30°)<br/>Left (+30°..+110°)<br/>Right (-110°..-30°)"]
    B --> C{"Front > 1.2 m?"}

    C -->|Yes| D["State: FORWARD<br/>vx = +0.30 m/s"]
    D --> D1{"One side < 0.6 m?"}
    D1 -->|Left close| D2["Drift Right<br/>vy = -0.125 m/s"]
    D1 -->|Right close| D3["Drift Left<br/>vy = +0.125 m/s"]
    D1 -->|Centered| D4["vy = 0.0 m/s"]

    C -->|No| E{"Left > Right AND<br/>Left > 0.6 m?"}
    E -->|Yes| F["State: TURN/DODGE LEFT<br/>vx = 0.0, vy = +0.25 m/s<br/>wz = +0.40 rad/s"]
    E -->|No| G{"Right >= Left AND<br/>Right > 0.6 m?"}
    G -->|Yes| H["State: TURN/DODGE RIGHT<br/>vx = 0.0, vy = -0.25 m/s<br/>wz = -0.40 rad/s"]
    G -->|No| I["State: DEAD END -> BACKUP<br/>vx = -0.20 m/s<br/>wz = +0.40 rad/s"]

    D2 --> J["Publish Twist to<br/>/mavros/setpoint_velocity/cmd_vel_unstamped"]
    D3 --> J
    D4 --> J
    F --> J
    H --> J
    I --> J
```

---

## Running the Pipeline

Open separate terminals on the Jetson Orin Nano and launch in order:

```bash
# Terminal 1: YDLIDAR G2 Driver
ros2 launch ydlidar_ros2_driver ydlidar_launch.py

# Terminal 2: Static TF (odom -> base_link)
# Ensure your static_transform_publisher for odom -> base_link -> laser_frame is running.

# Terminal 3: SLAM Toolbox
ros2 launch slam_toolbox online_async_launch.py slam_params_file:=/home/srushti/g2_slam_params.yaml use_sim_time:=false

# Terminal 4: MAVROS
# Launch apm.launch connected to CubeOrange+

# Terminal 5: Vision Pose Bridge (map -> base_link -> /mavros/vision_pose/pose)
python3 ~/pose_to_cube.py

# Terminal 6: RViz2 Visualization (Optional)
rviz2 -d ~/g2_map.rviz
# Tip: Under Displays -> Grid, set Plane Cell Count = 15 and Cell Size = 1 for a 15 m x 15 m grid.

# Terminal 7: Reactive Maze Avoidance Node
python3 ~/maze_avoidance.py
```

---

## Verification & Pre-Flight Checklist

### 1. Terminal Diagnostics
```bash
# Check sensor and pipeline frequencies
ros2 topic hz /scan                           # Expected: ~6–10 Hz
ros2 topic hz /map                            # Expected: ~1.0 Hz
ros2 topic hz /mavros/vision_pose/pose        # Expected: ~20.0 Hz

# Check live TF poses
ros2 run tf2_ros tf2_echo odom base_link
ros2 run tf2_ros tf2_echo map base_link

# Check MAVROS FCU connection
ros2 topic echo /mavros/state --once          # Expected: connected: true
```
*(Note: `[WARN] [mavros.global_position]: GP: No GPS fix` and `[WARN] [mavros.time]: TM: Wrong FCU time.` are normal indoors when `GPS_TYPE = 0`.)*

### 2. Mission Planner (`Ctrl+F` → MAVLink Inspector)
* **`VISION_POSITION_ESTIMATE` (#102):** Updates steadily at ~20 Hz as you move the drone horizontally (`X, Y`).
* **`DISTANCE_SENSOR` / Status → `rangefinder1`:** Updates to `~0.50 m` when lifting the drone 50 cm straight up (`Z`).

### 3. Safe Indoor Flight Sequence
1. **Bench Test (Props Off):** Run `python3 ~/maze_avoidance.py` and wave cardboard in front, left, and right of the YDLIDAR G2. Verify the output switches between `[FORWARD]`, `[TURN/DODGE LEFT]`, and `[TURN/DODGE RIGHT]`.
2. **Set EKF Origin:** In Mission Planner, right-click the Flight Data map → **Set Home Here → Set EKF Origin Here**.
3. **Hover Check:** Take off slowly in **`ALT_HOLD`** (verify TF-Luna altitude hold), then switch to **`LOITER`** (verify YDLIDAR G2 XY hold).
4. **Autonomous Test:** Switch to **`GUIDED`** mode while `maze_avoidance.py` is running. Always keep an **RC override switch** mapped to `LOITER` or `ALT_HOLD`.

---

## Troubleshooting

| Symptom | Cause | Fix |
| :--- | :--- | :--- |
| **`Message Filter dropping message: ... earlier than all the data in the transform cache`** | Timestamp lag between `/scan` and TF tree | Increase `transform_timeout: 1.0` and `tf_buffer_duration: 60.0` in `g2_slam_params.yaml`, then restart `slam_toolbox` and RViz2. |
| **Map stays small/frozen in RViz2** | Static odom or excessive `0.0` returns in `/scan` | Move/rotate the LiDAR to trigger map expansion; check non-zero returns per sweep with:<br/>`ros2 topic echo /scan --once --field ranges \| tr ',' '\n' \| grep -v " 0.0" \| wc -l` |
| **Grid corner doesn't match gray `/map` corner** | RViz2 `Grid` centers on `(0, 0)`, while `/map` grows from scan bounds | Purely visual. Optionally adjust **Grid → Offset (X, Y)** in RViz2; does not affect drone coordinates. |
| **`GP: No GPS fix` warning in MAVROS** | Default `global_position` plugin expects satellite GPS | Safe to ignore indoors (`GPS_TYPE = 0`). |
