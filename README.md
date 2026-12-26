# Vision-Guided Autonomous Payload Drop (PX4 · ROS 2 · Hailo-8L)

Autonomous UAV mission stack built for **SAE Aerothon 2025** (Team Aroha / AeroHades, CUSAT). While PX4 executes a pre-planned `AUTO.MISSION`, a Raspberry Pi 5 with a **Hailo-8L** accelerator runs YOLOv8s on a downward camera feed—interrupting the mission on target lock, aligning via 50 Hz `OFFBOARD` velocity control, descending to drop altitude, releasing the payload, and returning to launch.

<p align="center">
  <img src="docs/images/hil_demo.gif" alt="HIL Simulation Demo" width="800">
</p>

**Key Metrics (HIL Validated)**
* **Inference:** 25 FPS YOLOv8s on Raspberry Pi 5 + Hailo-8L NPU (`<100 ms` end-to-end latency)
* **Control:** 50 Hz `OFFBOARD` velocity loop, `<2 cm` lateral alignment accuracy in simulation
* **Reliability:** 50+ Hardware-in-the-Loop (HIL) flights with zero crashes

---

## System Architecture

<p align="center">
  <img src="docs/images/full_pipeline_overview.png" width="850" alt="System Architecture"/>
</p>

The stack is split into two decoupled ROS 2 Jazzy nodes (`hades_lander`):

* **`vision_node`** — Streams camera frames through a custom GStreamer + HailoRT pipeline (`hailonet` → `hailofilter`) with **leaky queues** to prevent buffer lag under load. Applies a confidence gate and an exponentially weighted moving average (30-frame history) before publishing normalized pixel error (`/bullseye/pixel_error`).
* **`bullseye_node`** — Runs an **8-state finite state machine** (`INIT` → `ARMING` → `MISSION_FLIGHT` → `TARGET_ACQUIRED` → `STABILIZING` → `PAYLOAD_DROP` → `RTL` / `MISSION_RECOVERY`):
  * Interrupts `AUTO.MISSION` with a MAVLink GPS reposition (`CMD 192`) to the last known target position before entering `OFFBOARD`.
  * Maps normalized image error to body-frame velocity via PID (yaw-rotated from PX4 odometry) and regulates altitude independently.
  * Triggers payload release via MAVLink actuator command (`CMD 187`), then switches to `AUTO.RTL` or resumes `AUTO.MISSION`.
  * Automatically reverts to `AUTO.MISSION` if target lock is lost for more than `N` frames.

---

## Validation & Flight Evidence

### 1. Real-World Outdoor Prototype Test
Early field validation of the vision-guided alignment and descent loop on custom quadcopter hardware (using precision landing on a ground marker as a proxy before switching to payload-drop altitude hold).

<p align="center">
  <img src="docs/images/Field_Test.gif" alt="Outdoor flight landing test" width="800">
</p>

### 2. Hardware Platform & Field Integration
| Competition Airframe (RPi 5 + Hailo-8L + PX4) |
| :---: | 
| <img src="docs/images/drone_hardware.jpg" width="460"/> |

### 3. Hardware-in-the-Loop (HIL) Test Bench
PX4 v1.17 SITL + Gazebo Harmonic run on a laptop, bridged over LAN to the Raspberry Pi 5 running live Hailo-8L inference and autonomy.

<p align="center">
  <img src="docs/images/hil_setup.png" width="850" alt="HIL Test Bench"/>
</p>

> *Note: Field deployment at Aerothon 2025 faced hardware/environmental constraints; the full autonomy loop was validated across 50+ HIL flights.*

### 4. State Machine & PX4 Mode Transitions
| Terminal State Transitions | PX4 Flight Log (`AUTO.MISSION → LOITER → OFFBOARD → RETURN`) |
| :---: | :---: |
| <img src="docs/images/terminal.png" width="420"/> | <img src="docs/images/flight_log_modes.png" width="420"/> |

<p align="center">
  <img src="docs/images/target_detection.png" width="480" alt="Target Detection"/>
</p>

---

## Repository Structure

* `hades_lander/` — Final ROS 2 package (`vision_node.py`, `vision_utils.py`, `bullseye_lander_node.py`)
* `launch/` & `config/` — Field deployment launch file and MAVROS config
* `archive/` — Iterative evolution from early monolithic OpenCV prototypes (`v0`–`v3`) to the final split ROS 2 architecture
* `docs/` — Architecture notes and HIL media
* `models/` — Notes on compiling and loading custom `.hef` binaries

---

<details>
<summary><strong>Runtime Requirements & HIL Execution Commands</strong></summary>

### Tested Environment
* **Companion:** Ubuntu 24.04 (RPi 5), ROS 2 Jazzy, Python 3.12, HailoRT 4.22.0, TAPPAS Core 5.0.0
* **Simulation / FCU:** PX4 v1.17, Gazebo Harmonic, MAVROS, QGroundControl

### Build (RPi 5)
```bash
cd ~/hades_ws
colcon build --packages-select hades_lander
source install/setup.bash
```

### Laptop (SITL + Bridge)
```bash
# 1. PX4 SITL
make px4_sitl gz_x500_mono_cam_down_baylands

# 2. MAVROS
ros2 launch mavros px4.launch fcu_url:="udp://:14540@127.0.0.1:14557"

# 3. Camera Bridge
ros2 run ros_gz_bridge parameter_bridge \
  /world/baylands/model/x500_mono_cam_down_0/link/camera_link/sensor/camera/image@sensor_msgs/msg/Image@gz.msgs.Image \
  --ros-args --remap \
  /world/baylands/model/x500_mono_cam_down_0/link/camera_link/sensor/camera/image:=/camera/image_raw
```

### Raspberry Pi 5 (Perception + Autonomy)
```bash
# 4. Vision Node (Hailo-8L)
ros2 run hades_lander vision_node --ros-args \
  -p hades_vision.hef_path:=/home/nyx/yolov8s_circle.hef \
  -p hades_vision.class_labels:="['circle']" \
  -p hades_vision.target_name:='circle'

# 5. Autonomy Node
ros2 run hades_lander bullseye_node
```

### Field Deployment (All on RPi 5)
```bash
ros2 launch hades_lander hades_launch.py
```

</details>

---

## Credits & License

* **Autonomy Software, HIL Setup & Integration:** Gautham P Sankar (Team Aroha / AeroHades, CUSAT)
* **Dataset & YOLOv8s Training:** Hridik A D, Karun Santhosh
* **License:** MIT (`LICENSE`)
