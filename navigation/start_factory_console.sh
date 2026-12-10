#!/usr/bin/env bash
# 只启动开发端 UI；不 source ROS、不自动连接机器狗。
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
exec /usr/bin/python3 -m ui.app "$@"
