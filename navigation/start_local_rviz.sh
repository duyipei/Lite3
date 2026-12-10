#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
set +u
source scripts/env_map_tools.bash
set -u
export ROS_DOMAIN_ID=93 ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export QT_X11_NO_MITSHM=1 LIBGL_ALWAYS_SOFTWARE=1
exec /usr/bin/python3 rviz/run_local.py "$@"
