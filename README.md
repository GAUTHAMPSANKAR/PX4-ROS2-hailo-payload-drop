# Vision-Guided Autonomous Payload Drop (PX4 · ROS 2 · Hailo-8L)

Onboard perception and guidance for a multirotor payload-delivery mission, developed within Team Aroha / AeroHades (CUSAT) for SAE Aerothon 2025. A Raspberry Pi 5 with a Hailo-8L NPU detects the drop target and takes over from the PX4 mission to align, descend, release and return.

## Demo

**Autonomous mission in simulation** (Raspberry Pi 5 in the loop)

<p align="center">
  <img src="docs/images/hil_demo.gif" alt="Autonomous mission in simulation" width="800">
</p>

**Outdoor alignment and landing test**

<p align="center">
  <img src="docs/images/Field_Test.gif" alt="Outdoor landing test" width="800">
</p>

## System Overview

<p align="center">
  <img src="docs/images/full_pipeline_overview.png" width="850" alt="System architecture"/>
</p>

| Layer | Implementation |
| :--- | :--- |
| Flight control | PX4 v1.17, interfaced through MAVROS |
| Companion computer | Raspberry Pi 5, ROS 2 Jazzy |
| Inference | YOLOv8s on Hailo-8L (25 FPS, Hailo inference benchmark) |
| Guidance | PID visual servoing, 50 Hz `OFFBOARD` velocity setpoints |

### Perception: `vision_node`
* GStreamer and HailoRT pipeline (`hailonet` → `hailofilter`), with leaky queues to discard backlog instead of accumulating latency.
* Confidence gating, then an exponentially weighted moving average over 30 frames to suppress detection jitter, trading some responsiveness for stability.
* Publishes normalized image-plane error on `/bullseye/pixel_error`.

### Guidance: `bullseye_node`
An 8-state machine: `INIT`, `ARMING`, `MISSION_FLIGHT`, `TARGET_ACQUIRED`, `STABILIZING`, `PAYLOAD_DROP`, `RTL`, `MISSION_RECOVERY`.

1. **Intercept:** on target lock, commands a reposition (`CMD 192`) to the last known target position, then enters `OFFBOARD`.
2. **Align:** converts image error to velocity commands, rotated by vehicle yaw from PX4 odometry. Altitude is regulated independently.
3. **Release:** triggers the payload actuator (`CMD 187`), then returns to launch or resumes the mission.
4. **Recover:** reverts to `AUTO.MISSION` after sustained target loss.

## Engineering Notes

**Target reacquisition after braking.** The change in vehicle attitude on stopping shifted the camera footprint enough to lose the target. A 360° yaw manoeuvre, managed by the state machine, exploits the camera's off-centre mounting to sweep the surrounding ground and recover the detection.

**Exposure-limited frame rate.** Indoor throughput fell as ambient light dropped. The cause was longer camera exposure times capping the capture rate, not the inference stage.

## Validation

PX4 SITL and Gazebo Harmonic ran on a laptop, linked over LAN to the Raspberry Pi 5 running live inference and guidance.

<p align="center">
  <img src="docs/images/hil_setup.png" width="850" alt="Test bench"/>
</p>

| State transitions | PX4 flight modes |
| :---: | :---: |
| <img src="docs/images/terminal.png" width="420"/> | <img src="docs/images/flight_log_modes.png" width="420"/> |

<p align="center">
  <img src="docs/images/target_detection.png" width="480" alt="Target detection"/>
  <img src="docs/images/drone_hardware.jpg" width="460" alt="Airframe"/>
</p>

The complete drop sequence was validated in simulation. Outdoor testing covered alignment and landing.

## Limitations and Future Work

| Limitation | Proposed improvement |
| :--- | :--- |
| Image error is not scaled by altitude or corrected for tilt (operating envelope below 10 m) | Project detections onto the ground plane |
| No dedicated handling of vision node failure or stale data | Add a detection watchdog and failsafe state |
| Landing error and detector metrics were not recorded | Log every run and evaluate the model on a held-out set |

Pilot override switches the vehicle to manual mode.

## Getting Started

**Tested environment**
* Companion: Ubuntu 24.04 (Raspberry Pi 5), ROS 2 Jazzy, Python 3.12, HailoRT 4.22.0, TAPPAS Core 5.0.0
* Simulation: PX4 v1.17, Gazebo Harmonic, MAVROS, QGroundControl

You need a compiled `.hef` model. See `models/`.

### Build (Raspberry Pi 5)
```bash
cd ~/hades_ws
colcon build --packages-select hades_lander
source install/setup.bash
```

### Simulation (laptop, each command in its own terminal)
```bash
# PX4 SITL (from the PX4-Autopilot directory)
make px4_sitl gz_x500_mono_cam_down_baylands

# MAVROS
ros2 launch mavros px4.launch fcu_url:="udp://:14540@127.0.0.1:14557"

# Camera bridge
ros2 run ros_gz_bridge parameter_bridge \
  /world/baylands/model/x500_mono_cam_down_0/link/camera_link/sensor/camera/image@sensor_msgs/msg/Image@gz.msgs.Image \
  --ros-args --remap \
  /world/baylands/model/x500_mono_cam_down_0/link/camera_link/sensor/camera/image:=/camera/image_raw
```

### Perception and autonomy (Raspberry Pi 5)
```bash
ros2 run hades_lander vision_node --ros-args \
  -p hades_vision.hef_path:=/path/to/yolov8s_circle.hef \
  -p hades_vision.class_labels:="['circle']" \
  -p hades_vision.target_name:='circle'

# In a second terminal
ros2 run hades_lander bullseye_node
```

### Field launch
```bash
ros2 launch hades_lander hades_launch.py
```

## Repository Structure

* `hades_lander/`: ROS 2 package (`vision_node.py`, `vision_utils.py`, `bullseye_lander_node.py`)
* `launch/`, `config/`: field launch file and MAVROS config
* `archive/`: earlier prototypes (`v0` to `v3`)
* `docs/`: architecture notes and media
* `models/`: notes on compiling and loading `.hef` binaries

## Credits and License

* **Autonomy software, simulation setup and integration:** Gautham P Sankar
* **Dataset and YOLOv8s training:** Hridik A D, Karun Santhosh
* **License:** MIT (`LICENSE`)
