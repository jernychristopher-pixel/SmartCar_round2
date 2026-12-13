#!/usr/bin/env bash
# Capture the Gazebo and RViz windows on the local X display.
set -euo pipefail
export DISPLAY="${DISPLAY:-:0}"
if [[ -z "${XAUTHORITY:-}" ]]; then
    XAUTHORITY="$(ls /run/user/1000/.mutter-Xwaylandauth.* 2>/dev/null | head -1 || true)"
    export XAUTHORITY
fi
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
out="$root/docs/gui"
mkdir -p "$out"
gazebo_id="$(xwininfo -root -tree 2>/dev/null | awk '/"Gazebo": \("gazebo" "gazebo"\)/ {print $1; exit}')"
rviz_id="$(xwininfo -root -tree 2>/dev/null | awk '/ - RViz": \("rviz2" "rviz2"\)/ {print $1; exit}')"
if [[ -n "$gazebo_id" ]]; then
    import -window "$gazebo_id" "$out/latest_gazebo.png"
    echo "gazebo -> $out/latest_gazebo.png"
fi
if [[ -n "$rviz_id" ]]; then
    import -window "$rviz_id" "$out/latest_rviz.png"
    echo "rviz   -> $out/latest_rviz.png"
fi
