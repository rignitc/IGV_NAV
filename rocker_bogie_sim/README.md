# `rocker_bogie_sim`

Gazebo Sim digital twin for testing the full 6-wheel / 4-steer `rocker_bogie_control` + `ekf_node` + `rtabmap` + `nav2` stack on uneven terrain before physical chassis assembly.

## Install Simulation Plugin (Once)

```bash
sudo apt install -y ros-jazzy-gz-ros2-control
```

## Launch

```bash
source ~/rover_ws/install/setup.bash

# Full stack (Gazebo headless + control + EKF + RTAB-Map + Nav2)
ros2 launch rocker_bogie_sim sim.launch.py

# Control + Gazebo only (for teleop testing)
ros2 launch rocker_bogie_sim sim.launch.py launch_nav:=false
```
