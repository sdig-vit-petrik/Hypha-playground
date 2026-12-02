# The playground's builder image: Hypha's builder (ARG BUILDER) with the system libraries the ports
# share. Hypha's image carries only what Hypha itself builds and tests, so the ports' libraries
# live here; scripts/builder-image.sh builds it. A library only one port needs goes in that
# port's own Dockerfile (FROM ${BUILDER}, which is then this image).
#
# Eigen: the autoware ports, robot_localization, the MRS ports and others. Boost (headers,
# filesystem, serialization, regex): image_proc, map_server, diagnostic_aggregator, the autoware
# ports. GeographicLib: applanix_driver, autoware_gnss_poser, autoware_map_projection_loader.
# GoogleMock: autoware_map_projection_loader's tests (GoogleTest is in Hypha's image). PCL,
# OpenCV (only libopencv-dev ships its CMake config), pugixml, yaml-cpp: the autoware ports.
# ccache: every build (scripts/build.sh), so that CI and a local rebuild skip unchanged units.
ARG BUILDER
FROM ${BUILDER}
# Retries: a slow mirror drops a fetch now and then, which failed the whole image.
RUN apt-get -o Acquire::Retries=5 update \
 && apt-get -o Acquire::Retries=5 install -y --no-install-recommends \
        ccache \
        libboost-dev \
        libboost-filesystem-dev \
        libboost-regex-dev \
        libboost-serialization-dev \
        libeigen3-dev \
        libgeographiclib-dev \
        libgmock-dev \
        libopencv-dev \
        libpcl-dev \
        libpugixml-dev \
        libyaml-cpp-dev \
 && rm -rf /var/lib/apt/lists/*
