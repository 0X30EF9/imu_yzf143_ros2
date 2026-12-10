#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
BASE_IMAGE="${BASE_IMAGE:-ros:humble-ros-base}"
IMAGE_NAME="${IMAGE_NAME:-imu-yzf143-ros2:dev}"
CONTAINER_WORKSPACE="/workspaces/ros2_ws"

DO_BUILD=1
USE_GUI=0
AUTO_COLCON=1
CMD_ARGS=()
while [[ $# -gt 0 ]]; do
  case "$1" in
    --no-build) DO_BUILD=0; shift ;;
    --rebuild) DO_BUILD=1; shift ;;
    --gui) USE_GUI=1; shift ;;
    --no-colcon) AUTO_COLCON=0; shift ;;
    -h|--help) echo "Usage: $0 [--no-build] [--no-colcon] [--gui] [-- <command...>]"; exit 0 ;;
    --) shift; CMD_ARGS+=("$@"); break ;;
    *) CMD_ARGS+=("$@"); break ;;
  esac
done

command -v docker >/dev/null 2>&1 || { echo "[ERROR] docker not found." >&2; exit 1; }
docker info >/dev/null 2>&1 || { echo "[ERROR] Docker daemon not reachable." >&2; exit 1; }

OS_NAME="$(uname -s)"
DOCKER_ARGS=()
case "${OS_NAME}" in
  Linux)
    HOST_UID="$(id -u)"; HOST_GID="$(id -g)"
    DOCKER_ARGS+=("--network" "host")
    if [ -n "${IMU_DEVICE:-}" ] && [ -e "${IMU_DEVICE}" ]; then
      DOCKER_ARGS+=("--device" "${IMU_DEVICE}:${IMU_DEVICE}")
    fi
    if [ "${USE_GUI}" -eq 1 ]; then
      DOCKER_ARGS+=("-e" "DISPLAY=${DISPLAY:-:0}")
      [ -d /tmp/.X11-unix ] && DOCKER_ARGS+=("-v" "/tmp/.X11-unix:/tmp/.X11-unix:rw")
    fi
    ;;
  *)
    HOST_UID="1000"; HOST_GID="1000"
    ;;
esac

if [ "${DO_BUILD}" -eq 1 ] || ! docker image inspect "${IMAGE_NAME}" >/dev/null 2>&1; then
  echo "[INFO] Building image ${IMAGE_NAME} ..."
  docker build --build-arg BASE_IMAGE="${BASE_IMAGE}" --build-arg USER_ID="${HOST_UID}" --build-arg GROUP_ID="${HOST_GID}" \
    -t "${IMAGE_NAME}" -f "${PROJECT_ROOT}/docker/Dockerfile" "${PROJECT_ROOT}"
fi

TTY_ARGS=(); [ -t 0 ] && [ -t 1 ] && TTY_ARGS+=("-it")
if [ ${#CMD_ARGS[@]} -gt 0 ]; then
  docker run --rm "${TTY_ARGS[@]}" "${DOCKER_ARGS[@]}" \
    -v "${PROJECT_ROOT}:${CONTAINER_WORKSPACE}/src/imu_yzf143_ros2" \
    -w "${CONTAINER_WORKSPACE}" "${IMAGE_NAME}" "${CMD_ARGS[@]}"
else
  INIT_CMD="exec /bin/bash"
  if [ "${AUTO_COLCON}" -eq 1 ]; then
    INIT_CMD="colcon build --symlink-install --packages-select imu_yzf143_ros2 && source install/setup.bash; exec /bin/bash"
  fi
  docker run --rm "${TTY_ARGS[@]}" "${DOCKER_ARGS[@]}" \
    -v "${PROJECT_ROOT}:${CONTAINER_WORKSPACE}/src/imu_yzf143_ros2" \
    -w "${CONTAINER_WORKSPACE}" "${IMAGE_NAME}" bash -lc "${INIT_CMD}"
fi
