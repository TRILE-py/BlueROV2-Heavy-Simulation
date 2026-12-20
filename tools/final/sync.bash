#!/bin/bash
set -eu
g=src/rov2_gazebo
p=install_humble/rov2_gazebo
install -m644 "$g"/launch/rov2_ardusub.launch.py "$p"/share/rov2_gazebo/launch/
install -m644 "$g"/config/{freshwater,custom_distance}.parm "$p"/share/rov2_gazebo/config/
install -m755 "$g"/scripts/{dvl_mavlink,ping_altimeter}.py "$p"/lib/rov2_gazebo/
