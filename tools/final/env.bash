# Source from workspace root
source /opt/ros/humble/setup.bash
source src/rov2_gazebo/scripts/setup_harmonic_local.bash
source install_humble/setup.bash
export PYTHONPATH="$PWD/external/.sitl-python:$PYTHONPATH" MAVLINK20=1 PYTHONDONTWRITEBYTECODE=1 ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=86 GZ_PARTITION=rovfinal_$$
export HOME=$(mktemp -d) ROS_LOG_DIR=$(mktemp -d)
