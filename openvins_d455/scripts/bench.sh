#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
cams=()
for d in /sys/bus/usb/devices/*; do
  if [[ -f $d/idVendor && $(cat "$d/idVendor") == 8086 && $(cat "$d/idProduct") == 0b5c ]]; then
    cams+=("$(realpath "$d")")
  fi
done
[[ ${#cams[@]} == 1 ]] || { echo 'Need exactly one D455'; exit 1; }
cam=${cams[0]}
[[ $(cat "$cam/serial") == LOCAL_ASIC_SERIAL ]] || { echo 'D455 ASIC mismatch'; exit 1; }
printf -v usb '/dev/bus/usb/%03d/%03d' "$(cat "$cam/busnum")" "$(cat "$cam/devnum")"
devices=(--device "$usb")
for d in /sys/class/video4linux/video* /sys/class/hidraw/hidraw*; do
  if [[ -e "$d" && $(realpath "$d") == "$cam/"* ]]; then devices+=(--device "/dev/${d##*/}"); fi
done
case "${1:-vio}" in
  camera) mode=camera ;;
  vio) mode=vio
    test -x install/ov_msckf/lib/ov_msckf/run_subscribe_msckf || { echo "Build not ready"; exit 1; } ;;
  *) exit 2 ;;
esac
exec docker run --rm --name ov-d455-bench --network none --runtime nvidia --init --shm-size 512m \
  -w /ov -v "$PWD:/ov:ro" -v /run/udev:/run/udev:ro "${devices[@]}" \
  -e ROS_DOMAIN_ID=84 -e ROS_LOCALHOST_ONLY=1 -e OV_MODE="$mode" \
  -e OPENBLAS_NUM_THREADS=1 -e OMP_NUM_THREADS=2 -e PYTHONDONTWRITEBYTECODE=1 \
  --entrypoint bash sha256:05e85a3f269f0ef65c67fcb3458a040755c096df9dfd18b4dcaeb0c328d4fbf3 -c '
    source /opt/ros/humble/setup.bash || exit 1
    if [ "$OV_MODE" = vio ]; then source /ov/install/local_setup.bash || exit 1; fi
    exec ros2 launch /ov/scripts/d455.launch.py'
