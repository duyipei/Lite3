#!/usr/bin/env bash
# Lite3 RTK stage-1 navigation entry (run on Jetson).
# relocalize: isolated SIMULATION_ONLY test only (ROS_DOMAIN_ID=97, localhost only).
# start: formal entry; refuses non-VALID georeference; stage-1 only supports --execute with valid map.
set -euo pipefail
PROJECT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
case "${1:-}" in
  relocalize|start|stop)
    exec python3 "$PROJECT_DIR/rtk_stage1/scripts/stage1_cli.py" navigation "$@"
    ;;
  *)
    echo "用法: bash scripts/factory_rtk_navigation.sh {relocalize MAP_ID|start MAP_ID [--execute]|stop}" >&2
    exit 2
    ;;
esac
