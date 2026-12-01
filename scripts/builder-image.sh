#!/usr/bin/env bash
# usage: builder-image.sh
#
# Prints the name of the playground's builder image for HYPHA_COMMIT, building it first when it
# is missing: Hypha's builder image of that commit (ghcr.io/sdig-vit-petrik/hypha-builder:<tag>,
# which docker/build.sh builder makes in the Hypha checkout) with docker/Dockerfile's libraries.
# The tag joins Hypha's tag and a hash of docker/Dockerfile, so a change to either builds anew.
# Environment: HYPHA_CHECKOUT (default <repo>/../Hypha; read only), HYPHA_COMMIT (default the
# file HYPHA_COMMIT).
set -euo pipefail

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
checkout="${HYPHA_CHECKOUT:-$root/../Hypha}"
commit="${HYPHA_COMMIT:-$(tr -d '[:space:]' < "$root/HYPHA_COMMIT")}"

hypha_tag="$(git -C "$checkout" rev-parse --short=12 "$commit:docker")-$(uname -m | sed 's/x86_64/amd64/;s/aarch64/arm64/')"
hypha_builder="ghcr.io/sdig-vit-petrik/hypha-builder:$hypha_tag"
if ! docker image inspect "$hypha_builder" > /dev/null 2>&1; then
  echo "builder-image.sh: no image $hypha_builder; build it in $checkout with docker/build.sh builder" >&2
  exit 1
fi

image="hypha-playground-builder:$hypha_tag-$(git hash-object "$root/docker/Dockerfile" | cut -c1-12)"
if ! docker image inspect "$image" > /dev/null 2>&1; then
  echo "builder-image.sh: building $image (once per Hypha builder and docker/Dockerfile)" >&2
  docker build -q --build-arg "BUILDER=$hypha_builder" -t "$image" "$root/docker" > /dev/null
fi
echo "$image"
