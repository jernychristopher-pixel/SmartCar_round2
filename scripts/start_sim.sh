#!/usr/bin/env bash
set -eo pipefail
round2_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ ! -f "$round2_root/install/local_setup.bash" ]]; then
    echo '请先运行 scripts/build.sh。' >&2
    exit 1
fi
source "$round2_root/scripts/env.bash"
exec ros2 launch round2_bringup bringup.launch.py simulation:=true "$@"
