#!/usr/bin/env bash
set -euo pipefail
VISION_ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
exec /usr/bin/python3 "$VISION_ROOT/scripts/manage.py" "$@"
