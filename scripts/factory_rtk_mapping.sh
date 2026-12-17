#!/usr/bin/env bash
# Lite3 RTK stage-1 mapping/check entry (run on Jetson).
# RTK mapping (start) is supported OUTDOORS ONLY and requires explicit --outdoor.
set -euo pipefail
PROJECT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
case "${1:-}" in
  start|status|stop)
    exec python3 "$PROJECT_DIR/rtk_stage1/scripts/stage1_cli.py" mapping "$@"
    ;;
  gnss-check|indoor-check|self-test|verify-factory)
    exec python3 "$PROJECT_DIR/rtk_stage1/scripts/stage1_cli.py" "$@"
    ;;
  *)
    echo "用法: bash scripts/factory_rtk_mapping.sh {start MAP_ID --outdoor|status|stop|gnss-check|indoor-check|self-test}" >&2
    exit 2
    ;;
esac
