#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
docker run --rm --name ov-d455-rebuild --network none -u "$(id -u):$(id -g)" -e HOME=/tmp -e MAKEFLAGS=-j3 -e CMAKE_BUILD_PARALLEL_LEVEL=3 -v "$PWD:/ov" -w /ov --entrypoint bash sha256:05e85a3f269f0ef65c67fcb3458a040755c096df9dfd18b4dcaeb0c328d4fbf3 -c 'source /opt/ros/humble/setup.bash && colcon build --executor sequential --event-handlers console_direct+ --cmake-args -DBoost_DIR=/usr/lib/cmake/Boost-1.80.0 "-Uboost_*_DIR" -DCMAKE_BUILD_TYPE=Release "-DCMAKE_CXX_FLAGS_RELEASE=-O2 -g0 -DNDEBUG" -DDISABLE_MATPLOTLIB=ON -DBUILD_TESTING=OFF'
