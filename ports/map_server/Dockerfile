# The playground builder image (docker/Dockerfile) with map_server's system libraries; scripts/in-container.sh builds it.
ARG BUILDER
FROM ${BUILDER}
RUN apt-get update \
 && apt-get install -y --no-install-recommends libbullet-dev libsdl1.2-compat-dev libsdl-image1.2-dev \
 && rm -rf /var/lib/apt/lists/*
