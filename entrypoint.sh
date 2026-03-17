#!/bin/bash

# Source ROS 2
echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> ~/.bashrc
source ~/.bashrc
echo "Sourced ROS 2 ${ROS_DISTRO}"

exec "$@"
