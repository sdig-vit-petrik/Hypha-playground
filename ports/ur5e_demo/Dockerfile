# The playground builder image (docker/Dockerfile) with ur5e_demo's system libraries; scripts/in-container.sh builds it. KDL is
# the system's; MuJoCo and Ruckig are built from their pinned sources by the port's CMake.
ARG BUILDER
FROM ${BUILDER}
RUN apt-get update \
 && apt-get install -y --no-install-recommends liborocos-kdl-dev pkgconf \
 && rm -rf /var/lib/apt/lists/*
