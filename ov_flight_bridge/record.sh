#!/bin/bash
set -e
source /opt/ros/humble/setup.bash
if test -f /probe/install/local_setup.bash; then source /probe/install/local_setup.bash; fi
# Do not subscribe to the sole-reader PX4 input or preview.
extra=()
if [[ ${1:-} == preview ]]; then extra+=(/ov_bridge/preview); fi
exec ros2 bag record -s sqlite3 -d 60 --max-cache-size 4194304 -o /data/bag "${extra[@]}" \
 /openvins/poseimu /fmu/out/vehicle_local_position /fmu/out/vehicle_status \
 /fmu/out/vehicle_attitude /fmu/out/estimator_status_flags /fmu/out/vehicle_odometry
