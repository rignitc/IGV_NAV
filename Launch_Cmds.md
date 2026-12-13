# Launch Commands & Step-by-Step Test Guide

## Before You Start (Every Terminal)

Run these two lines in **every new SSH/terminal window** before running any `ros2` command:

```bash
source /opt/ros/jazzy/setup.bash
source ~/rover_ws/install/setup.bash
```

> **Rules to avoid conflicts:**
> - **Never** run `sim.launch.py` (Gazebo) and `hardware.launch.py` (real ESP32-S3) at the same time on the same `ROS_DOMAIN_ID`, or their `/robot_description` and `/controller_manager` nodes will collide.
> - **Steering mode:** Everything defaults to **6-wheel fixed-steer skid-steer** (`enable_steering:=false`). To enable the 4 corner ST3215 servos, add `enable_steering:=true` to `hardware.launch.py` or `sim.launch.py` (or set `enable_steering: true` in `rocker_bogie_control/config/rover_params.yaml`).

---

## 1. Gazebo Sim Twin + Foxglove (No Physical Hardware)

Use this to test driving, rocker-bogie suspension articulation, ramps, and Nav2 without connecting the ESP32-S3 or D435i.

1. **Terminal 1 — Start Headless Gazebo Sim & Proving Ground Markers:**
   ```bash
   ros2 launch rocker_bogie_sim sim.launch.py headless:=true launch_nav:=false enable_sim_camera:=false
   ```
   *(Wait until it prints `Configured and activated wheel_controller`. Add `enable_steering:=true` to test 4-corner Ackermann/point-turn steering.)*

2. **Terminal 2 — Start Foxglove Bridge:**
   ```bash
   ros2 launch foxglove_bridge foxglove_bridge_launch.xml
   ```
   Find your Pi's IP with `hostname -I`, then in **Foxglove Studio** on your laptop:
   - Open connection → `ws://<PI_IP>:8765`
   - In the **3D** panel settings, set **Fixed frame** to `odom`
   - Under **Topics**, enable `/sim_world_markers` (terrain mesh + ramp + obstacles), `/robot_description`, and `TF`

3. **Terminal 3 — Drive with Keyboard:**
   ```bash
   ros2 run teleop_twist_keyboard teleop_twist_keyboard
   ```
   Press `i` (forward), `,` (reverse), `j`/`l` (turn in place), `u`/`o` (curved turns), `k` (stop).

> *(Optional)* On a PC/laptop with a local display and GPU, pass `headless:=false enable_sim_camera:=true` to open the Gazebo GUI and simulate the D435i RGB-D camera. To test full SLAM + Nav2 in sim, pass `launch_nav:=true`.

---

## 2. ESP32-S3 Bench Drive Test (Pi + ESP32-S3)

Use this to verify USB-CDC communication, motor directions, and wheel encoders on the bench.

1. **Terminal 1 — Hardware + Controller (`6W skid-steer`):**
   ```bash
   ros2 launch rocker_bogie_hardware hardware.launch.py
   ```
   *(If your 4 ST3215 corner steering servos are wired on `/dev/servo_bus`, add `enable_steering:=true`.)*

2. **Terminal 2 — Drive with Keyboard:**
   ```bash
   ros2 run teleop_twist_keyboard teleop_twist_keyboard
   ```

3. **Terminal 3 — Verify Feedback:**
   ```bash
   ros2 topic hz /joint_states        # should be ~100 Hz
   ros2 topic echo /odom --once       # check wheel odometry
   ros2 topic echo /wheel_controller/commands
   ```

---

## 3. Handheld D435i 3D Mapping & Trajectory (Pi + D435i Only)

Use this to test the RealSense D435i, Madgwick IMU filter, visual-inertial odometry, and RTAB-Map by walking around with the camera.

1. **Terminal 1 — D435i + Visual-Inertial Odom + RTAB-Map:**
   ```bash
   ros2 launch rocker_bogie_navigation slam_nav2.launch.py use_visual_odom:=true launch_nav2:=false
   ```

2. **Terminal 2 — Foxglove Bridge:**
   ```bash
   ros2 launch foxglove_bridge foxglove_bridge_launch.xml
   ```
   In Foxglove 3D panel: set **Fixed frame** to `map` and enable `/trajectory`, `/odom`, `/cloud_map`, and `TF`. *(Keep Image panels closed over Wi-Fi to avoid lag.)*

3. **Terminal 3 — Optional Loop-Closure Check:**
   ```bash
   ros2 run rocker_bogie_navigation eval_odom.py
   ```
   Walk a closed loop back to your starting mark and press `Ctrl+C` to print Hz, path length, and closure error.

---

## 4. Full Rover Stack (Pi + ESP32-S3 + D435i + EKF + RTAB-Map + Nav2)

Use this for full autonomous driving and 3D sensor fusion (`/odom` + `/imu/data` → `/odometry/filtered`).

1. **Terminal 1 — Drive Hardware (let EKF own `odom -> base_footprint` TF):**
   ```bash
   ros2 launch rocker_bogie_hardware hardware.launch.py publish_odom_tf:=false
   ```
   *(Add `enable_steering:=true` if using the ST3215 servos.)*

2. **Terminal 2 — D435i + 3D EKF + RTAB-Map + Nav2:**
   ```bash
   ros2 launch rocker_bogie_navigation slam_nav2.launch.py
   ```
   *(To test EKF fusion on the bench without Nav2 planning, add `launch_nav2:=false`.)*

3. **Terminal 3 — Foxglove or Teleop:**
   ```bash
   ros2 launch foxglove_bridge foxglove_bridge_launch.xml
   # OR:
   ros2 run teleop_twist_keyboard teleop_twist_keyboard
   ```

---

## Quick Troubleshooting Checks

```bash
hostname -I                        # check current Pi IP for Foxglove
lsusb                              # confirm ESP32-S3 (303a:4001) and D435i (8086:0b3a)
ros2 node list                     # see active ROS 2 nodes
ros2 control list_controllers      # confirm wheel_controller & joint_state_broadcaster are active
ros2 topic hz /imu/data            # confirm D435i IMU (~200 Hz)
```
