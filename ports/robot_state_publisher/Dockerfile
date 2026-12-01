# The playground builder image (docker/Dockerfile) with robot_state_publisher's system library; scripts/in-container.sh builds it.
ARG BUILDER
FROM ${BUILDER}
RUN apt-get update \
 && apt-get install -y --no-install-recommends libtinyxml2-dev \
 && rm -rf /var/lib/apt/lists/*
