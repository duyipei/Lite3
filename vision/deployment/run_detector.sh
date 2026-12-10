#!/usr/bin/env bash
set -eo pipefail
VISION_ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
source /opt/ros/foxy/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}
export ROS_LOG_DIR="$VISION_ROOT/logs/ros"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
export OPENCV_FFMPEG_CAPTURE_OPTIONS='rtsp_transport;tcp|fflags;nobuffer|flags;low_delay'
mkdir -p "$ROS_LOG_DIR"
cd -- "$VISION_ROOT"
exec /usr/bin/python3 -u "$VISION_ROOT/scripts/detector_node.py" "$@"
