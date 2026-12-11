# The ROS 2 side of the Autoware comparison: the original Autoware nodes of the packages the ports are taken from, built from the same
# upstream commits (autoware.repos), and the two adapters (src/compare_adapters). Built by compare/autoware/build-ros2.sh, which stages the
# context: this directory, and vendor/ (the files of ports/applanix_driver/src that compare_adapters compiles).
#
# The build is bounded (MAKEFLAGS -j4, two colcon workers): an unbounded make -j has OOMed before.
FROM ros:humble

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        git python3-vcstool python3-colcon-common-extensions python3-rosdep build-essential \
        ros-humble-rmw-cyclonedds-cpp ros-humble-rosbag2-storage-default-plugins \
    && rm -rf /var/lib/apt/lists/*

ARG MAKEFLAGS=-j4
ARG COLCON_WORKERS=2
ENV MAKEFLAGS=${MAKEFLAGS}
ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

# The Autoware packages (and what they need of the workspace). compare_adapters is built after them, from its own layer.
ARG AUTOWARE_PACKAGES="autoware_crop_box_filter autoware_ground_filter autoware_euclidean_cluster autoware_shape_estimation \
autoware_detected_object_feature_remover autoware_multi_object_tracker autoware_map_projection_loader autoware_gnss_poser \
autoware_gyro_odometer autoware_ekf_localizer applanix_msgs"

WORKDIR /opt/autoware
COPY autoware.repos /opt/autoware/autoware.repos
# One layer: the sources (shallow, by commit), the system dependencies of the closure of the packages only, the build. The sources and the
# build tree go at the end, but the applanix repository that compare_adapters compiles from (and its package.xml, which colcon finds).
RUN set -ex; \
    . /opt/ros/humble/setup.sh; \
    mkdir -p src; \
    vcs import --shallow src < autoware.repos; \
    # the applanix repository carries its own copy of autoware_sensing_msgs (the same files as autoware_msgs'); the workspace has one
    touch src/applanix/autoware_sensing_msgs/COLCON_IGNORE; \
    paths="$(colcon list --packages-up-to ${AUTOWARE_PACKAGES} --paths-only)"; \
    apt-get update; \
    rosdep update --rosdistro humble; \
    rosdep install --from-paths ${paths} --ignore-src -y --rosdistro humble \
        --dependency-types build --dependency-types buildtool --dependency-types build_export --dependency-types buildtool_export --dependency-types exec; \
    colcon build --packages-up-to ${AUTOWARE_PACKAGES} --parallel-workers ${COLCON_WORKERS} --event-handlers console_cohesion+ \
        --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF; \
    rm -rf build log; \
    find src -mindepth 1 -maxdepth 1 ! -name applanix -exec rm -rf {} +; \
    rm -rf /var/lib/apt/lists/* /root/.cache

# The adapters; vendor/ is the port's gsof_from_ros.{hpp,cpp}, staged by build-ros2.sh.
COPY src/compare_adapters /opt/autoware/src/compare_adapters
COPY vendor /opt/autoware/src/compare_adapters/vendor
RUN set -ex; \
    . /opt/ros/humble/setup.sh; \
    apt-get update; \
    rosdep install --from-paths src/compare_adapters --ignore-src -y --rosdistro humble \
        --skip-keys "applanix_msgs autoware_sensing_msgs" \
        --dependency-types build --dependency-types buildtool --dependency-types build_export --dependency-types buildtool_export --dependency-types exec; \
    . /opt/autoware/install/setup.sh; \
    colcon build --packages-select compare_adapters --parallel-workers ${COLCON_WORKERS} --event-handlers console_cohesion+ \
        --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF; \
    rm -rf build log; \
    rm -rf /var/lib/apt/lists/* /root/.cache

COPY smoke.sh /opt/autoware/smoke.sh
# every shell of the image has the workspace; the entrypoint of the ros image sources ROS only
RUN printf '#!/bin/bash\nset -e\nsource "/opt/ros/$ROS_DISTRO/setup.bash" --\nsource /opt/autoware/install/setup.bash --\nexec "$@"\n' > /ros_entrypoint.sh
