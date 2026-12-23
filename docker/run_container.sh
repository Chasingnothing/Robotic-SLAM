#!/usr/bin/env bash
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"

IMAGE_NAME="${IMAGE_NAME:-hw3_noetic:latest}"
CONTAINER_NAME="${CONTAINER_NAME:-hw3_lio}"
USE_GPU="${USE_GPU:-auto}"

docker rm -f "$CONTAINER_NAME" >/dev/null 2>&1 || true

xhost +local:docker >/dev/null 2>&1 || true

GPU_ARGS=()
if [ "$USE_GPU" = "true" ] || { [ "$USE_GPU" = "auto" ] && docker info 2>/dev/null | grep -qi "nvidia"; }; then
  GPU_ARGS=(--gpus all -e NVIDIA_DRIVER_CAPABILITIES=all)
  echo "Using NVIDIA GPU passthrough."
else
  echo "Running in CPU mode (set USE_GPU=true to force NVIDIA GPU passthrough)."
fi

PROXY_ARGS=()
[ -n "${HTTP_PROXY:-${http_proxy:-}}" ] && PROXY_ARGS+=(-e "HTTP_PROXY=${HTTP_PROXY:-$http_proxy}")
[ -n "${HTTPS_PROXY:-${https_proxy:-}}" ] && PROXY_ARGS+=(-e "HTTPS_PROXY=${HTTPS_PROXY:-$https_proxy}")
[ -n "${ALL_PROXY:-${all_proxy:-}}" ] && PROXY_ARGS+=(-e "ALL_PROXY=${ALL_PROXY:-$all_proxy}")
[ -n "${NO_PROXY:-${no_proxy:-}}" ] && PROXY_ARGS+=(-e "NO_PROXY=${NO_PROXY:-$no_proxy}")

docker run -d \
  --name "$CONTAINER_NAME" \
  "${GPU_ARGS[@]}" \
  --network host \
  --ipc=host \
  --privileged \
  -e DISPLAY="${DISPLAY:-:0}" \
  -e QT_X11_NO_MITSHM=1 \
  "${PROXY_ARGS[@]}" \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v "$REPO_DIR:/workspace:rw" \
  "$IMAGE_NAME" \
  sleep infinity

echo "Container $CONTAINER_NAME started (mounted $REPO_DIR -> /workspace)."
