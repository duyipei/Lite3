#!/usr/bin/env bash
# 独立于界面的室外 RTK 原厂建图备份入口（在虚拟机运行）。
# 用法见: bash scripts/factory_rtk_mapping_backup.sh --help
set -euo pipefail
DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec python3 "$DIR/factory_rtk_mapping_backup.py" "$@"
