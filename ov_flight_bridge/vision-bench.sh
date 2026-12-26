#!/usr/bin/env bash
# Camera and VIO only, no FC input publisher.
cd "$(dirname "$0")" || exit 1
test "$(docker inspect -f '{{.State.Running}}' ov-dds-base)" = true || exit 2
set -e

reportdir=$(mktemp -d cold.XXXXXX)
echo "$reportdir"
u=$PWD/../isaac_ros-dev/third_party/uxrce_install/microxrcedds_agent-2.4.2
test -x "$u/bin/MicroXRCEAgent"
mode=camera
image=sha256:05e85a3f269f0ef65c67fcb3458a040755c096df9dfd18b4dcaeb0c328d4fbf3
opts=(--rm --init --network host --ipc container:ov-dds-base --log-driver local --log-opt max-size=5m --log-opt max-file=3
 -e ROS_DOMAIN_ID=0 -e ROS_LOCALHOST_ONLY=0 -e OV_MODE=vio -e OPENBLAS_NUM_THREADS=1 -e OMP_NUM_THREADS=2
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

nohup docker run "${opts[@]}" --name ov-bench-real "$image" -c '
set -e
source /opt/ros/humble/setup.bash
source /probe/install/local_setup.bash
source /ov/install/local_setup.bash
ros2 launch /ov/scripts/d455.launch.py &
cam=$!
timeout 195 bash -c "while kill -0 $cam; do sleep 2; done" 
' > "$reportdir/camera.log" 2>&1 </dev/null &
echo $!
