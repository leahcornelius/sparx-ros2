#!/bin/bash
set -e
source /opt/ros/jazzy/setup.bash
case "$1" in
  base|description) source "$HOME/sparx/ros2_ws/install/setup.bash" ;;
  lidar) source "$HOME/sparx_sensors/ros2_ws/install/setup.bash" ;;
esac
exec python3 -u /opt/sparx/monitor.py "$1"
