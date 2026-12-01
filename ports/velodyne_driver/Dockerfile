# The playground builder image (docker/Dockerfile) with velodyne_driver's system library; scripts/in-container.sh builds it.
ARG BUILDER
FROM ${BUILDER}
RUN apt-get update \
 && apt-get install -y --no-install-recommends libpcap-dev \
 && rm -rf /var/lib/apt/lists/*
