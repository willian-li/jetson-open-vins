#!/usr/bin/env bash
set -eu
profile="$(dirname "$(realpath "$0")")/agent-udp.xml"
test -s "$profile"
export FASTRTPS_DEFAULT_PROFILES_FILE="$profile"
export LD_LIBRARY_PATH="/agent/lib:${LD_LIBRARY_PATH:-}"
exec /agent/bin/MicroXRCEAgent udp4 -p 8888
