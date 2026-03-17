ARG ROS_DISTRO=humble
ARG GZ_VERSION=ionic

FROM osrf/ros:humble-desktop-full
ENV ROS_DISTRO=${ROS_DISTRO}
SHELL ["/bin/bash", "-c"]


# Use Cyclone DDS as middleware
RUN apt-get update && apt-get isntall -y --no-install-recommends \
      ros-${ROS_DISTRO}-rmw-cyclonedds-cpp
ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp


# Create Colcon workspace with external dependencies
RUN mkdir -p /ros2_ws/src
WORKDIR /ros2_ws/src
COPY dependencies.repos .
RUN vcs import < dependencies.repos


# Build the base Colcon workspace, installing dependencies first
WORKDIR /ros2_ws
RUN source /opt/ros/${ROS_DISTRO}/setup.bash \
      && apt-get update -y \
      && rosdep install --from-pahts src --ignore-src --rosdistro ${ROS_DISTRO} -y \
      && colcon build --symlink-install
      

# Remove display warnings
RUN mkdir /tmp/runtime-root
ENV XDG_RUNTIME_DIR "/tmp/runtime-root"
RUN chmod -R 0700 /tmp/runtime-root
ENV NO_AT_BRIDGE 1


# Set up the entrypoint
WORKDIR /ros2_ws
COPY entrypoint.sh /
ENTRYPOINT [ "/entrypoint.sh" ]

