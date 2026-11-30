# Source this file; it does not start any nodes.
_round2_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
_round2_tf2=/home/jerry/SmartCar/assessment/M3/M3-3/build/tf2_overlay/install/setup.bash
if [[ -f "$_round2_tf2" ]]; then
    source "$_round2_tf2"
fi
if [[ -f "$_round2_root/install/local_setup.bash" ]]; then
    source "$_round2_root/install/local_setup.bash"
fi
unset _round2_root _round2_tf2
