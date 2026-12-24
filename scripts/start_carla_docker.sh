#!/usr/bin/env bash
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
IMAGE="${CARLA_IMAGE:-carlasim/carla:1.0}"
MODE="${1:-gui}"

COMMON_ARGS=(
  --rm
  --name adas_vnv_carla
  --device=nvidia.com/gpu=all
  --net=host
  --user "$(id -u):$(id -g)"
  -e ROS_DOMAIN_ID=42
  -e CYCLONEDDS_URI=file:///tmp/cyclonedds.xml
  -v "$REPO_ROOT/config/cyclonedds.xml:/tmp/cyclonedds.xml:ro"
)

if [[ "$MODE" == "--headless" ]]; then
  echo "Launching CARLA 1.0 (headless, native ROS 2 + CycloneDDS)..."
  docker run "${COMMON_ARGS[@]}" \
    "$IMAGE" \
    bash CarlaUnreal.sh -RenderOffScreen -nosound --ros2 --rmw=cyclonedds
else
  echo "Launching CARLA 1.0 (GUI, native ROS 2 + CycloneDDS)..."
  xhost +local:docker >/dev/null 2>&1 || true
  docker run "${COMMON_ARGS[@]}" \
    -e DISPLAY="$DISPLAY" \
    -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
    "$IMAGE" \
    bash CarlaUnreal.sh -nosound --ros2 --rmw=cyclonedds
fi
