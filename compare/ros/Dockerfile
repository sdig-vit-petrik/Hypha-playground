# The released binary of one ROS 1 Noetic package, as `apt install ros-noetic-<package>` gives it.
#   docker build --build-arg ROS_PACKAGE=imu_filter_madgwick -t hypha-playground-ros:<port> compare/ros
FROM ros:noetic
ARG ROS_PACKAGE
RUN apt-get update \
    && apt-get install -y --no-install-recommends "ros-noetic-$(echo "$ROS_PACKAGE" | tr _ -)" \
    && rm -rf /var/lib/apt/lists/*
