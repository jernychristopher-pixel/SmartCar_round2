#!/usr/bin/env bash
# Save into a new directory each time. A failed save leaves no half-written pair.
set -eo pipefail
repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source "$repo_root/scripts/env.bash"
output_root="${1:-$repo_root/maps/runs}"
mkdir -p -- "$output_root"
output_root="$(cd -- "$output_root" && pwd)"
stamp="$(date +%Y%m%d-%H%M%S)"
stage="$(mktemp -d "$output_root/.saving-$stamp-XXXXXX")"
trap 'rm -f -- "$stage/campus.pgm" "$stage/campus.yaml"; rmdir -- "$stage" 2>/dev/null || true' EXIT
# Nav2 writes unknown as gray 205 (occupancy ~0.196). Keep it above free_thresh
# when map_server reloads the trinary map.
# Use a relative basename so YAML remains usable if the finished directory is moved.
(cd "$stage" && ros2 run nav2_map_server map_saver_cli -t /map -f campus \
    --fmt pgm --mode trinary --free 0.18 --occ 0.65 \
    --ros-args -p save_map_timeout:=12.0 -p map_subscribe_transient_local:=true)
test -s "$stage/campus.yaml" && test -s "$stage/campus.pgm" || exit 1
# The SLAM map frame starts at the spawn pose. Shift the YAML origin into the
# site/world frame so the map lines up with campus_map_v2 (P1 requirement).
python3 - "$stage/campus.yaml" "${MAP_SPAWN_X:--6.0}" "${MAP_SPAWN_Y:--13.0}" <<'PY'
import sys, yaml
path, dx, dy = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
data = yaml.safe_load(open(path))
origin = data['origin']
origin[0] += dx
origin[1] += dy
with open(path, 'w') as handle:
    yaml.safe_dump(data, handle, default_flow_style=None, sort_keys=False)
PY
dest="$output_root/${stage##*/.saving-}"
mv -T -- "$stage" "$dest"
trap - EXIT
printf '已保存 %s/campus.yaml 和 campus.pgm\n' "$dest"
