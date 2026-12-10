#!/usr/bin/env bash
set -euo pipefail
VISION_ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
ROBOT=${1:?Usage: bash vision/deployment/deploy.sh user@reachable-host}
[[ "$ROBOT" =~ ^[a-zA-Z0-9_.-]+@[a-zA-Z0-9_.-]+$ ]] || { echo 'Invalid SSH target' >&2; exit 2; }
ssh -o BatchMode=yes -o ConnectTimeout=7 "$ROBOT" 'python3 -' <<'PY'
from pathlib import Path
import json
root=Path('/home/ysc/lite3_vision')
if not (root/'models/yolo11n_fp16.engine').is_file():raise SystemExit('Existing TensorRT engine missing; no engine will be built')
runtime=root/'results/runtime.json'
if runtime.exists():
 data=json.loads(runtime.read_text());proc=Path('/proc')/str(data['pid'])
 if (proc/'cmdline').exists():
  command=(proc/'cmdline').read_bytes()
  if b'detector_node.py' in command and data['run_id'].encode() in command:raise SystemExit('Stop vision detector before deploying')
PY
ARCHIVE=$(mktemp /tmp/lite3-vision.XXXXXXXX.tar.gz)
trap 'rm -f -- "$ARCHIVE"' EXIT
tar --exclude='__pycache__' --exclude='*.pyc' -C "$VISION_ROOT" -czf "$ARCHIVE" scripts config deployment tests docs README.md .gitignore
REMOTE_ARCHIVE="/tmp/lite3-vision-deploy-$$.tar.gz"
scp -o ConnectTimeout=10 "$ARCHIVE" "$ROBOT:$REMOTE_ARCHIVE"
ssh -o BatchMode=yes -o ConnectTimeout=7 "$ROBOT" "tar -xzf '$REMOTE_ARCHIVE' -C /home/ysc/lite3_vision && rm -f '$REMOTE_ARCHIVE'"
echo 'Deployed source only to /home/ysc/lite3_vision; existing models unchanged.'
