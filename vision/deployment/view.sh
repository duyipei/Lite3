#!/usr/bin/env bash
set -euo pipefail
VISION_ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
# Reuse the VM's existing OpenCV and PyQt5; isolate GUI plugin paths from ROS/venvs.
unset PYTHONPATH LD_LIBRARY_PATH QT_PLUGIN_PATH QT_QPA_PLATFORM_PLUGIN_PATH
export PYTHONDONTWRITEBYTECODE=1
exec /usr/bin/python3 "$VISION_ROOT/scripts/view_detection.py" "$@"
