#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
exec 9>.flight.lock
flock -n 9 || exit 2
running(){ [[ $(docker inspect -f '{{.State.Running}}' "$1" 2>/dev/null) == true ]]; }
case "${1:-}" in
 status)
  docker ps --format "{{.Names}} {{.Status}}" --filter name=ov-
  for c in ov-rec ov-link; do docker logs --tail 3 "$c" 2>&1 || true; done
  exit;;
 stop-ground)
  python3 -B ground-check.py
  for c in ov-link ov-camera ov-rec; do
    if running "$c"; then docker stop -t 25 "$c"; fi
  done
  exit;;
 preview|ground-live) ;;
 *) echo 'preview | ground-live PROPS-OFF | status | stop-ground'; exit 2;;
esac
output=preview
if [[ $1 == ground-live ]]; then
  [[ ${2:-} == PROPS-OFF ]] || exit 2
  python3 -B ground-check.py
  output=reviewed-live
fi
running ov-dds-base || exit 3
for c in ov-camera ov-link ov-rec ov-bench-real; do
 if running "$c"; then echo "busy: $c"; exit 4; fi
done
test -x build/bridge
test "$(df -Pk . | awk 'NR==2{print $4}')" -gt 5242880
mode=camera

image=sha256:05e85a3f269f0ef65c67fcb3458a040755c096df9dfd18b4dcaeb0c328d4fbf3
opts=(--rm --init --network host --ipc container:ov-dds-base --log-driver local --log-opt max-size=5m --log-opt max-file=3
 -e ROS_DOMAIN_ID=0 -e ROS_LOCALHOST_ONLY=0 -e OV_MODE=vio -e OPENBLAS_NUM_THREADS=1 -e OMP_NUM_THREADS=2
 -e HOME=/tmp -e PYTHONDONTWRITEBYTECODE=1 -e MODE="$mode" -v "$PWD/../openvins_px4_bridge/fc15/probe/install:/probe/install:ro"
 -w /work --entrypoint bash)
opts+=(-v "$PWD:/work:ro" --stop-signal SIGINT)
base=("${opts[@]}")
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


mkdir -p records
d=$(mktemp -d "$PWD/records/$(date +%Y%m%d-%H%M%S)-$1.XXXXXX")
echo "$d"
docker run -d "${base[@]}" --name ov-rec -v "$d:/data" "$image" /work/record.sh "$1"
docker run -d "${opts[@]}" --name ov-camera "$image" -c '
set -e
source /opt/ros/humble/setup.bash
source /probe/install/local_setup.bash
source /ov/install/local_setup.bash
exec ros2 launch /ov/scripts/d455.launch.py' 
for i in {1..30}; do
 if docker logs ov-rec 2>&1 | grep -F 'Subscribed to topic' | grep -F /fmu/out/vehicle_attitude >/dev/null; then break; fi
 sleep 1
done
running ov-rec && running ov-camera || exit 5
docker logs ov-rec 2>&1 | grep -F 'Subscribed to topic' | grep -F /fmu/out/vehicle_attitude >/dev/null
if [[ $1 == ground-live ]]; then python3 -B ground-check.py; fi
docker run -d "${base[@]}" --name ov-link -e OV_OUTPUT="$output" -v "$d:/data" "$image" -c '
set -e
source /opt/ros/humble/setup.bash
source /probe/install/local_setup.bash
exec /work/build/bridge >>/data/bridge.log 2>&1'
echo 'Started, NOT a flight clearance. Check bridge.log and PX4 separately.'
