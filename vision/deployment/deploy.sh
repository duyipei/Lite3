#!/usr/bin/env bash
set -euo pipefail
VISION_ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
ROBOT=${1:?Usage: bash vision/deployment/deploy.sh user@reachable-host}
[[ "$ROBOT" =~ ^[a-zA-Z0-9_.-]+@[a-zA-Z0-9_.-]+$ ]] || { echo 'Invalid SSH target' >&2; exit 2; }
ssh -o BatchMode=yes -o ConnectTimeout=7 "$ROBOT" 'python3 -' <<'PY'
from pathlib import Path
import json,fcntl
root=Path('/home/ysc/lite3_vision')
if not (root/'models/yolo11n_fp16.engine').is_file():raise SystemExit('Existing TensorRT engine missing; no engine will be built')
relay=root/'results/relay.lock'
if relay.exists():
 lock=relay.open()
 try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
 except BlockingIOError:raise SystemExit('Close video clients and wait for relay idle exit')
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
ssh -o BatchMode=yes -o ConnectTimeout=7 "$ROBOT" bash -s -- "$REMOTE_ARCHIVE" <<'REMOTE'
set -euo pipefail
cd /home/ysc/lite3_vision
mkdir -p backups results
exec 8>>results/manager.lock
flock -n 8
exec 9>>results/detector.lock
flock -n 9
exec 7>>results/relay.lock
flock -n 7
backup=$(mktemp -d backups/pre_split_XXXXXXXX)
cp -a scripts config deployment tests docs README.md "$backup/"
echo "Previous self-developed vision files saved in $backup"
tar -xzf "$1"
for file in scripts/{jpeg_worker,latest_http,preview_client,view_detection}.py \
            config/{detector_ffmpeg,detector_nvdec}.yaml deployment/view.sh \
            tests/{compare_decoder_threads,profile_viewer,run_fault_checks,run_window_close_check}.py; do
    if [[ -f "$file" && -f "$backup/$file" ]]; then
        cmp "$file" "$backup/$file" && rm -- "$file"
    fi
done
if [[ -f results/pipeline ]]; then mv results/pipeline "$backup/pipeline"; fi
rm -f -- "$1"
REMOTE
echo 'Deployed self-developed vision code only. Existing models unchanged.'
