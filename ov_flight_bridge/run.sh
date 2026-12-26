#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
mode=${1:-test}
case "$mode" in test|camera|preview) ;; *) echo "unsupported mode"; exit 2;; esac
image=sha256:05e85a3f269f0ef65c67fcb3458a040755c096df9dfd18b4dcaeb0c328d4fbf3
opts=(--rm --init --network none --ipc private --shm-size 512m --log-driver local --log-opt max-size=5m --log-opt max-file=3
 -e ROS_DOMAIN_ID=84 -e ROS_LOCALHOST_ONLY=1 -e OV_MODE=vio -e OPENBLAS_NUM_THREADS=1 -e OMP_NUM_THREADS=2
 -e HOME=/tmp -e PYTHONDONTWRITEBYTECODE=1 -e MODE="$mode" -v "$PWD/../openvins_px4_bridge/fc15/probe/install:/probe/install:ro"
 -w /work --entrypoint bash)
if [[ $mode == test ]]; then
  opts+=(--user 1000:1000 -v "$PWD:/work")
else
  opts+=(-v "$PWD:/work:ro")
fi
if [[ $mode == camera ]]; then
  cams=()
  for dev in /sys/bus/usb/devices/*; do
    if [[ -r "$dev/serial" && $(cat "$dev/serial") == LOCAL_ASIC_SERIAL ]]; then cams+=("$(realpath "$dev")"); fi
  done
  [[ ${#cams[@]} == 1 ]] || exit 3
  cam=${cams[0]}
  printf -v usb '/dev/bus/usb/%03d/%03d' "$(cat "$cam/busnum")" "$(cat "$cam/devnum")"
  opts+=(--device "$usb" --runtime nvidia -v "$PWD/../openvins_d455:/ov:ro" -v /run/udev:/run/udev:ro)
  for d in /sys/class/video4linux/video* /sys/class/hidraw/hidraw*; do
    if [[ -e $d && $(realpath "$d") == "$cam/"* ]]; then opts+=(--device "/dev/${d##*/}"); fi
  done
fi
exec docker run "${opts[@]}" --name ov-isolated-"$mode" "$image" -c '
set -e
source /opt/ros/humble/setup.bash
source /probe/install/local_setup.bash
if [[ $MODE == test ]]; then
  g++ -std=c++17 -Wall -Wextra -Werror test.cpp -o test
  ./test
  cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
  cmake --build build -j2
  ./build/bridge &
  pid=$!
  trap "kill -INT $pid" EXIT
  python3 -Bu smoke.py
elif [[ $MODE == camera ]]; then
  source /ov/install/local_setup.bash
  ros2 launch /ov/scripts/d455.launch.py &
  camera=$!
  trap "kill -INT $camera" EXIT
  ./build/bridge &
  pid=$!
  trap "kill -INT $camera $pid" EXIT
  python3 -Bu camera_check.py
else
  exec ./build/bridge
fi'
