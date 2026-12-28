# Source in a fresh shell. The settings stay local to the current shell.
source /opt/ros/jazzy/setup.bash || return 1
source "$HOME/sparx_ws/install/local_setup.bash" || return 1
unset ROS_STATIC_PEERS ROS_DISCOVERY_SERVER ROS_LOCALHOST_ONLY ROS_SUPER_CLIENT
export ROS_DOMAIN_ID=71 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
CYCLONEDDS_URI=$(cat "$(dirname "${BASH_SOURCE[0]}")/loopback.xml") || return 1
export CYCLONEDDS_URI PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
