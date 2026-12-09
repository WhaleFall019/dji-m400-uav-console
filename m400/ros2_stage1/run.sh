#!/bin/bash
set -eo pipefail
project="$(cd -- "$(dirname -- "$0")" && pwd)"
mode="${1:-disabled}"
case "$mode" in
    disabled|sim|psdk) ;;
    *) printf 'Usage: %s [disabled|sim|psdk]\n' "$0" >&2; exit 2 ;;
esac
source /opt/ros/humble/setup.bash
source "$project/install/local_setup.bash"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"
if [[ "$mode" == sim ]]; then
    export ROS_DOMAIN_ID="${M400_SIM_DOMAIN_ID:-94}"
fi
exec "$project/install/lib/m400_stage1/flight_bridge" --ros-args \
    --params-file "$project/install/share/m400_stage1/config/stage1.yaml" -p "backend:=$mode"
