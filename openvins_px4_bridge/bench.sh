#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
test "$#" = 0
root=$PWD
cd ../openvins_d455
cams=()
for d in /sys/bus/usb/devices/*; do
  if [[ -f $d/idVendor && $(cat "$d/idVendor") == 8086 && $(cat "$d/idProduct") == 0b5c ]]; then
    cams+=("$(realpath "$d")")
  fi
done
[[ ${#cams[@]} == 1 ]]
cam=${cams[0]}
[[ $(cat "$cam/serial") == LOCAL_ASIC_SERIAL ]]
printf -v usb '/dev/bus/usb/%03d/%03d' "$(cat "$cam/busnum")" "$(cat "$cam/devnum")"
devices=(--device "$usb")
for d in /sys/class/video4linux/video* /sys/class/hidraw/hidraw*; do
  if [[ -e "$d" && $(realpath "$d") == "$cam/"* ]]; then devices+=(--device "/dev/${d##*/}"); fi
done
exec docker run --rm --name ov-preview-only --network none --ipc private --runtime nvidia --init --shm-size 512m \
  -w /bridge -v "$PWD:/ov:ro" -v "$root:/bridge:ro" -v /run/udev:/run/udev:ro "${devices[@]}" \
  -v "$PWD/../isaac_ros-dev/install/px4_msgs:/msgs:ro" \
  -v "$PWD/../isaac_ros-dev/build/px4_msgs:/workspaces/isaac_ros-dev/build/px4_msgs:ro" \
  -e ROS_DOMAIN_ID=84 -e ROS_LOCALHOST_ONLY=1 -e OPENBLAS_NUM_THREADS=1 -e OMP_NUM_THREADS=2 -e PYTHONDONTWRITEBYTECODE=1 \
  --entrypoint bash sha256:05e85a3f269f0ef65c67fcb3458a040755c096df9dfd18b4dcaeb0c328d4fbf3 -c '
    set -e
    source /opt/ros/humble/setup.bash
    source /ov/install/local_setup.bash
    export PYTHONPATH=/msgs/local/lib/python3.10/dist-packages:$PYTHONPATH
    export LD_LIBRARY_PATH=/msgs/lib:$LD_LIBRARY_PATH
    export OV_MODE=vio
    python3 -u node.py &
    bridge=$!
    ros2 launch /ov/scripts/d455.launch.py &
    camera=$!
    trap "kill -INT $camera $bridge 2>/dev/null || true" EXIT TERM INT
    wait -n "$camera" "$bridge"
  '
