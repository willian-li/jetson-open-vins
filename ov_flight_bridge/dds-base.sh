#!/usr/bin/env bash
# Explicit ground start only. Never restart the agent with a vision container.
cd "$(dirname "$0")" || exit 1
set -e
test ! -n "$(docker ps -q -f name=^/ov-bench-real$)"
u=$PWD/../isaac_ros-dev/third_party/uxrce_install/microxrcedds_agent-2.4.2
test -x "$u/bin/MicroXRCEAgent"
mode=camera
image=sha256:05e85a3f269f0ef65c67fcb3458a040755c096df9dfd18b4dcaeb0c328d4fbf3
opts=(--rm --init --network host --ipc shareable --shm-size 512m --log-driver local --log-opt max-size=5m --log-opt max-file=3
 -e ROS_DOMAIN_ID=0 -e ROS_LOCALHOST_ONLY=0 -e OV_MODE=vio -e OPENBLAS_NUM_THREADS=1 -e OMP_NUM_THREADS=2
 -e HOME=/tmp -e PYTHONDONTWRITEBYTECODE=1 -e MODE="$mode" -v "$PWD/../openvins_px4_bridge/fc15/probe/install:/probe/install:ro"
 -w /work --entrypoint bash)
if docker inspect ov-dds-base >/dev/null 2>&1; then exit 2; fi
docker run -d "${opts[@]}" -v "$u:/agent:ro" --name ov-dds-base "$image" -c 'source /opt/ros/humble/setup.bash && source /probe/install/local_setup.bash && LD_LIBRARY_PATH=/agent/lib:$LD_LIBRARY_PATH exec /agent/bin/MicroXRCEAgent udp4 -p 8888'
