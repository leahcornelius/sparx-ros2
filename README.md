# Sparx ROS2 MVP

This is the first ROS2 Jazzy base bridge for Sparx.

It assumes:

- ESP32 is connected to the Raspberry Pi over USB serial.
- ESP32 firmware accepts:
  - `PING`
  - `ARM <seq> <0|1>`
  - `DRV <seq> <throttle> <steering>`
  - `STOP <seq>`
  - `CFG <seq> <key> <value>`
- Cytron motor driver is in mixed RC mode:
  - RC1 = throttle
  - RC2 = steering

So this ROS node maps:

- `/cmd_vel.linear.x` -> throttle
- `/cmd_vel.angular.z` -> steering

It does **not** do left/right track mixing.

## Install dependencies

```bash
sudo apt update
sudo apt install -y \
  python3-colcon-common-extensions \
  python3-serial \
  ros-jazzy-geometry-msgs \
  ros-jazzy-std-msgs \
  ros-jazzy-teleop-twist-keyboard
```

If serial permissions fail:

```bash
sudo usermod -aG dialout $USER
sudo reboot
```

## Build

```bash
cd ~/sparx_robot/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Run base node on Pi

```bash
ros2 launch sparx_base base.launch.py
```

## Test from same Pi

In another terminal:

```bash
source /opt/ros/jazzy/setup.bash
source ~/sparx_robot/ros2_ws/install/setup.bash
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}, angular: {z: 0.0}}" -r 10
```

Stop:

```bash
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.0}, angular: {z: 0.0}}" -1
```

## Keyboard teleop

On the teleop machine:

```bash
source /opt/ros/jazzy/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Make sure the Pi and teleop machine share the same `ROS_DOMAIN_ID`.

Example:

```bash
export ROS_DOMAIN_ID=42
```

Use the same value on both machines.
