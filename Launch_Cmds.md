# Launch Commands & Step-by-Step Field Guide

This guide is written so anyone on the team can connect over SSH, find the current IP/serial ports dynamically, and run either the **Simulation** or **Real Rover** step by step.

---

## 0. Connecting Over SSH & Finding Dynamic IP / Ports

Since the Raspberry Pi's Wi-Fi IP and USB serial ports (`/dev/ttyUSB0`, `/dev/ttyACM0`, etc.) can change across networks or reboots, check them first:

1. **On your Laptop/PC (SSH into the Pi):**
   ```bash
   ssh rover@igvpi.local
   # If mDNS (.local) does not resolve on your Wi-Fi, use the Pi's current IP:
   ssh rover@<PI_IP>
   ```
2. **On the Pi (find current IP & connected USB devices):**
   ```bash
   hostname -I                      # Current Pi IP (use the first IPv4 address for Foxglove / Base Station UI)
   ls -la /dev/ttyUSB* /dev/ttyACM* # Current ESP32 / ESP32-S3 serial port
   lsusb                            # Confirm RealSense D435i (8086:0b3a)
   ```
3. **In EVERY new Pi terminal, source ROS 2 and the workspace first:**
   ```bash
   source /opt/ros/jazzy/setup.bash
   source ~/rover_ws/install/setup.bash
   ```

> **Important Rules:**
> - **Never** run `sim.launch.py` (Gazebo) and `hardware.launch.py` (real ESP32) at the same time on the same `ROS_DOMAIN_ID`, or `/robot_description` and `/controller_manager` will collide.
> - **Drive Mode:** Everything defaults to **6-wheel fixed-steer skid-steer** (`enable_steering:=false`). Pass `enable_steering:=true` to enable 4-corner ST3215 steering servos.
> - **Changing Serial Port:** If the ESP32 shows up on `/dev/ttyUSB1` instead of `/dev/ttyUSB0`, update `serial_port` in `rocker_bogie_hardware/config/esp32_hardware_params.yaml` (no rebuild needed with `--symlink-install`).

---

## 1. Base Station Web UI + Gazebo Sim (5-Task PoC Arena)

Use this to test all 5 ROBOFEST PoC tasks from your PC browser without physical hardware.

- **Pi Terminal 1 — Start Robofest 12m × 8m Gazebo Arena:**
  ```bash
  ros2 launch rocker_bogie_sim sim.launch.py headless:=true launch_nav:=false enable_sim_camera:=false world:=/home/rover/rover_ws/install/rocker_bogie_sim/share/rocker_bogie_sim/worlds/robofest_poc.sdf
  ```
- **Pi Terminal 2 — Start Interactive 5-Task Mission Executive:**
  ```bash
  ros2 run rocker_bogie_navigation poc_mission_executive.py --ros-args -p use_sim_time:=true -p use_gt_pose:=true
  ```
- **Pi Terminal 3 — Start Lightweight Base Station Server:**
  ```bash
  ros2 run rocker_bogie_navigation base_station_server.py --ros-args -p use_sim_time:=true -p use_gt_pose:=true
  # Optional custom port if 8080 is busy: -p port:=8090
  ```
- **On your Laptop/PC Browser:**
  Open **`http://<PI_IP>:8080`** (replace `<PI_IP>` with `hostname -I` output, or `http://igvpi.local:8080`). Click any individual task (**Task 1..5**) or **Run Full 5-Task Mission**, and use **STOP / ABORT** anytime.

---

## 2. Gazebo Sim Twin + Foxglove 3D Viewer (No Physical Hardware)

- **Pi Terminal 1 — Headless Gazebo Sim + Terrain/Obstacle Markers:**
  ```bash
  ros2 launch rocker_bogie_sim sim.launch.py headless:=true launch_nav:=false enable_sim_camera:=false
  ```
  *(Pass `enable_steering:=true` to test 4-corner Ackermann/point-turn steering; pass `launch_nav:=true` to include EKF + RTAB-Map + Nav2.)*
- **Pi Terminal 2 — Foxglove Bridge:**
  ```bash
  ros2 launch foxglove_bridge foxglove_bridge_launch.xml
  # Optional custom port: port:=8766
  ```
- **Pi Terminal 3 — Keyboard Teleop:**
  ```bash
  ros2 run teleop_twist_keyboard teleop_twist_keyboard
  ```
- **On your Laptop/PC (Foxglove Studio):**
  Connect to **`ws://<PI_IP>:8765`**, set **Fixed frame** to **`odom`**, and enable `/sim_world_markers`, `/robot_description`, and `TF`.

---

## 3. Real Rover — ESP32 Manual Drive & Bench Check

- **Pi Terminal 1 — ESP32 Drive + 6W Skid-Steer Controller:**
  ```bash
  ros2 launch rocker_bogie_hardware hardware.launch.py
  ```
  *(Add `enable_steering:=true` if ST3215 servos are connected on `/dev/servo_bus`.)*
- **Pi Terminal 2 — Keyboard Teleop:**
  ```bash
  ros2 run teleop_twist_keyboard teleop_twist_keyboard
  ```
- **Pi Terminal 3 — Verify Feedback (Optional):**
  ```bash
  ros2 topic hz /joint_states        # ~100 Hz
  ros2 topic echo /wheel_controller/commands
  ros2 control list_controllers
  ```

---

## 4. Real Rover — Encoderless 5-Task PoC Autonomy (ESP32 + D435i + Base Station UI)

Uses **D435i Visual-Inertial Odometry (`rgbd_odometry` + 200 Hz IMU)** for localization instead of wheel encoders.

- **Pi Terminal 1 — ESP32 Drive (disable wheel `/odom` so D435i owns `/odom` & TF):**
  ```bash
  ros2 launch rocker_bogie_hardware hardware.launch.py enable_wheel_odom:=false
  ```
- **Pi Terminal 2 — D435i + Madgwick IMU + Visual Odometry + RTAB-Map:**
  ```bash
  ros2 launch rocker_bogie_navigation slam_nav2.launch.py use_visual_odom:=true launch_rsp:=false launch_nav2:=false
  ```
- **Pi Terminal 3 — PoC Vision Detector (STOP Sign + Parking Bay):**
  ```bash
  ros2 run rocker_bogie_navigation poc_vision_node.py
  ```
- **Pi Terminal 4 — Interactive 5-Task Mission Executive:**
  ```bash
  ros2 run rocker_bogie_navigation poc_mission_executive.py
  ```
- **Pi Terminal 5 — Base Station Web UI:**
  ```bash
  ros2 run rocker_bogie_navigation base_station_server.py
  ```
- **On your Laptop/PC Browser:**
  Open **`http://<PI_IP>:8080`** to monitor live pose, IMU pitch/roll, camera stream, and trigger tasks or **STOP / ABORT**.

---

## 5. Handheld D435i 3D Mapping & Trajectory (Pi + D435i Only)

- **Pi Terminal 1 — D435i + Visual-Inertial Odom + RTAB-Map:**
  ```bash
  ros2 launch rocker_bogie_navigation slam_nav2.launch.py use_visual_odom:=true launch_nav2:=false
  ```
- **Pi Terminal 2 — Foxglove Bridge:**
  ```bash
  ros2 launch foxglove_bridge foxglove_bridge_launch.xml
  ```
  In Foxglove (`ws://<PI_IP>:8765`), set **Fixed frame** = `map` and enable `/trajectory`, `/odom`, `/cloud_map`, `TF`.
- **Pi Terminal 3 — Loop-Closure Evaluation (Optional):**
  ```bash
  ros2 run rocker_bogie_navigation eval_odom.py
  ```

---

## 6. Full Rover Stack with Encoders (ESP32 + D435i + 3D EKF + RTAB-Map + Nav2)

When all wheel encoders are active and calibrated:

- **Pi Terminal 1 — Hardware (`publish_odom_tf:=false` so 3D EKF owns `odom -> base_footprint`):**
  ```bash
  ros2 launch rocker_bogie_hardware hardware.launch.py publish_odom_tf:=false
  ```
- **Pi Terminal 2 — D435i + 3D EKF + RTAB-Map + Nav2:**
  ```bash
  ros2 launch rocker_bogie_navigation slam_nav2.launch.py
  ```
- **Pi Terminal 3 — Base Station UI or Foxglove:**
  ```bash
  ros2 run rocker_bogie_navigation base_station_server.py
  # OR:
  ros2 launch foxglove_bridge foxglove_bridge_launch.xml
  ```

---

## 7. Firmware Flashing & Serial Monitor (On the Pi)

Always use `~/.local/bin/pio` (PlatformIO Core 6.2.0; do not use `/usr/bin/pio`):

```bash
cd ~/rover_ws/src/IGV_NAV/esp32_s3_firmware

# Flash classic ESP32 DevKit V1 (/dev/ttyUSB0):
~/.local/bin/pio run -e esp32dev -t upload

# Flash ESP32-S3 DevKitC-1 (/dev/ttyACM0):
~/.local/bin/pio run -e esp32-s3-devkitc-1 -t upload

# Flash standalone bench motor/encoder diagnostic sketch:
~/.local/bin/pio run -e diag -t upload
~/.local/bin/pio device monitor -p /dev/ttyACM0 -b 115200
```
