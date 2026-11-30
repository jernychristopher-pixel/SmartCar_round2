#!/usr/bin/env bash
set -eo pipefail
round2_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source "$round2_root/scripts/env.bash"
cd "$round2_root"
export CMAKE_BUILD_PARALLEL_LEVEL=1
export MAKEFLAGS=-j1
nice -n 10 ionice -c 3 colcon build --base-paths src --symlink-install \
  --executor sequential --cmake-args -DBUILD_TESTING=OFF
