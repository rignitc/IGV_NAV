# Launch Commands & Test Scenarios

Always source the workspace in each new terminal before running ROS 2 commands:

```bash
source /opt/ros/jazzy/setup.bash
source ~/rover_ws/install/setup.bash
```

> **Important:** Never run `hardware.launch.py` and `sim.launch.py` at the same time on the same `ROS_DOMAIN_ID` (42), or their `/robot_description` and `/controller_manager` nodes will collide.

---

## 1. Gazebo Sim Twin (No Physical Hardware)

### Option A: View in MobaXterm (Gazebo GUI)
- **Terminal 1 (MobaXterm SSH):**
  ```bash
  LIBGL_ALWAYS_SOFTWARE=1 ros2 launch rocker_bogie_sim sim.launch.py headless:=false launch_nav:=false
  ```
  *(If `rgbd_camera` lags over X11, add `enable_sim_camera:=false` to test driving & steering physics smoothly.)*

- **Terminal 2 (Teleop):**
  ```bash
  ros2 run teleop_twist_keyboard teleop_twist_keyboard
  ```

### Option B: Headless Pi + Foxglove on Windows (Fastest)
- **Terminal 1 (Sim):**
  ```bash
  ros2 launch rocker_bogie_sim sim.launch.py headless:=true launch_nav:=false enable_sim_camera:=false
  ```
- **Terminal 2 (Foxglove Bridge):**
  ```bash
  ros2 launch foxglove_bridge foxglove_bridge_launch.xml
  ```
  Connect Foxglove on Windows to `ws://<PI_IP>:8765` (check Pi IP with `hostname -I`), set **Fixed frame** to `odom`, and enable `TF`, `/odom`, and `URDF` (`/robot_description`).
- **Terminal 3 (Teleop):**
  ```bash
  ros2 run teleop_twist_keyboard teleop_twist_keyboard
  ```

---

## 2. ESP32-S3 Drive Bench Test (Pi + ESP32-S3)

- **Terminal 1 (Hardware + Controller):**
  ```bash
  ros2 launch rocker_bogie_hardware hardware.launch.py
  ```
- **Terminal 2 (Teleop):**
  ```bash
  ros2 run teleop_twist_keyboard teleop_twist_keyboard
  ```
- **Terminal 3 (Verify):**
  ```bash
  ros2 topic hz /joint_states        # should be ~100 Hz
  ros2 topic echo /odom --once       # verify wheel odometry
  ros2 topic echo /wheel_controller/commands
  ```

---

## 3. Handheld D435i 3D Mapping & Trajectory (Pi + D435i Only)

- **Terminal 1 (D435i + Visual-Inertial Odom + RTAB-Map):**
  ```bash
  ros2 launch rocker_bogie_navigation slam_nav2.launch.py use_visual_odom:=true launch_nav2:=false
  ```
- **Terminal 2 (Foxglove Bridge for Windows 3D View):**
  ```bash
  ros2 launch foxglove_bridge foxglove_bridge_launch.xml
  ```
  In Foxglove 3D panel: **Fixed frame** = `map`, enable `/trajectory`, `/odom`, `/cloud_map`, `TF`. *(Keep Image panels closed over Wi-Fi to avoid lag.)*
- **Terminal 3 (Optional Ground-Truth Closure Check):**
  ```bash
  ros2 run rocker_bogie_navigation eval_odom.py
  ```
  Walk a closed loop back to your starting mark and press `Ctrl+C` to print Hz, path length, and closure error.

---

## 4. Full Rover Stack (Pi + ESP32-S3 + ST3215 Servos + D435i)

- **Terminal 1 (Drive + Steering Hardware; EKF owns `odom -> base_footprint` TF):**
  ```bash
  ros2 launch rocker_bogie_hardware hardware.launch.py enable_steering:=true publish_odom_tf:=false
  ```
- **Terminal 2 (D435i + 3D EKF + RTAB-Map + Nav2):**
  ```bash
  ros2 launch rocker_bogie_navigation slam_nav2.launch.py
  ```
- **Terminal 3 (Foxglove or Teleop):**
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
ros2 topic hz /imu/data            # confirm D435i IMU (~200 Hz)
```
