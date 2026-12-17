#!/bin/bash
# No ROS CLI, node, process control, or change of current directory.
set -eu
umask 077
root="$(cd "$(dirname "$0")/../.." && pwd)"
exec /usr/bin/python3 -B - "$root" "$@" <<'PY'
import argparse
import hashlib
import os
from pathlib import Path
import sys
import time

root = Path(sys.argv.pop(1))
sys.path.insert(0, str(root/'ui/backend'))
import mapping_diagnostics as d
from factory_mapping_orchestrator import ROOT, PINS

parser = argparse.ArgumentParser(description='Read existing UI observations and /proc only')
parser.add_argument('--seconds', type=int, default=90)
parser.add_argument('--log', type=Path, help='Fresh manual launch log, written by the operator')
args = parser.parse_args()
if args.seconds < 1 or (args.log and args.log.exists()):
    parser.error('Use a positive duration and a new log path')
out = root/'results'/time.strftime('manual_factory_baseline_%Y%m%d_%H%M%S')
out.mkdir(parents=True)
print(out,flush=True)
info = d.runtime()
info['prefix'] = next((str(Path(p)) for p in os.getenv('AMENT_PREFIX_PATH','').split(':')
                       if p and (Path(p)/'share/ament_index/resource_index/packages/faster_lio').is_file()),'unavailable')
hashes = {}
for filename in PINS:
    try:
        hashes[filename] = hashlib.sha256(Path(filename).read_bytes()).hexdigest()
    except OSError:
        hashes[filename] = 'unavailable'
d.write(out/'runtime_environment.json',info)
initial = d.processes(ROOT)
timeline = {'started':time.time()}
capture = d.Capture()
seen,events = {},{}
offset = 0
ready = False
sensor = {'processes':initial,'topics':'unavailable'}
try:
    while time.time()-timeline['started'] < args.seconds:
        for file in Path('/proc').glob('[0-9]*/cmdline'):
            try:
                argv = os.fsdecode(file.read_bytes()).split('\0')
                if not (Path(argv[0]).name=='run_mapping_online' or
                        any(argv[i:i+3]==['launch','faster_lio','mapping_c16.launch.py'] for i in range(3))):
                    continue
                if file.parent.name not in seen:
                    row = d.process(file.parent)
                    try:
                        env = os.fsdecode((file.parent/'environ').read_bytes()).split('\0')
                        row['env'] = d.environment(dict(v.split('=',1) for v in env if '=' in v))
                    except OSError:
                        row['env']='unavailable'
                    seen[file.parent.name] = row
                    if 'launch_observed' not in timeline:
                        timeline['launch_observed']=time.time()
                        capture = d.Capture()
            except (OSError,ValueError,IndexError):
                continue
        if args.log:
            offset = d.events(args.log,events,offset)
        packets=[]
        for path in Path('/dev/shm').glob('lite3-observer-%d-*.json'%os.getuid()):
            try:
                if path.is_symlink() or path.stat().st_uid!=os.getuid():
                    continue
            except OSError:
                continue
            packet=d.read(path)
            if 0<=time.monotonic()-packet.get('mono',-100)<2 and packet.get('status',{}).get('identity')==d.identity(d.processes(ROOT)):
                packets.append(packet)
        packet = packets[0] if len(packets)==1 else {}
        if 'launch_observed' not in timeline or ('topics' in sensor and packet):
            sensor=packet.get('status',{'processes':initial,'topics':'unavailable'})
            if sensor.get('ready') and not ready:
                print('传感器数据就绪，请核对现场和两次起始姿态',flush=True)
                ready=True
            if ready and not sensor.get('ready'):
                print('传感器数据中断，请检查链路',flush=True)
                ready=False
        if not timeline.get('capture_end'):
            capture.add(packet)
            if 'launch_observed' in timeline and (time.time()-timeline['launch_observed']>=45 or
                    time.time()-events.get('imu_done',{}).get('observed',time.time())>=3):
                timeline['capture_end']=time.time()
        if 'finish_done' in events:
            break
        time.sleep(.4)
except KeyboardInterrupt:
    pass
finally:
    d.write(out/'startup_timeline.json',dict(timeline,ended=time.time(),events=events or 'unavailable'))
    d.write(out/'sensor_snapshot.json',dict(sensor,initial=initial,final=d.processes(ROOT)))
    d.write(out/'process_snapshot.json',dict(hashes=hashes,processes=seen or 'unavailable'))
    d.write(out/'imu_initialization.json',dict(capture.summary(),events=events or 'unavailable'))
PY
