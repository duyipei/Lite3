#!/usr/bin/env python3
"""Start/stop only this deployment's detector, checking PID birth time and command."""
import argparse
import fcntl
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time
import uuid

from settings import ROOT, read_config
import socket

RUNTIME=ROOT/'results/runtime.json'


def identity(pid):
    try:
        # comm is parenthesized and may contain spaces; field 22 is starttime.
        text=Path('/proc/%d/stat'%pid).read_text()
        fields=text[text.rfind(')')+2:].split()
        command=Path('/proc/%d/cmdline'%pid).read_bytes().replace(b'\0',b' ').decode()
        return fields[19],fields[0],command
    except (FileNotFoundError,ProcessLookupError):return None


def alive(data):
    current=identity(data['pid'])
    return bool(current and current[0]==data['start_ticks'] and current[1]!='Z' and
        str(ROOT/'scripts/detector_node.py') in current[2] and data['run_id'] in current[2])


def load_runtime():
    return json.loads(RUNTIME.read_text()) if RUNTIME.exists() else None


def change_fps(data, fps):
    if not data or not alive(data):raise SystemExit('Vision detector is stopped')
    directory=Path(data['run_dir'])
    request=directory/'rate_request.json';temporary=request.with_suffix('.tmp')
    temporary.write_text(json.dumps(dict(run_id=data['run_id'],fps=fps)));temporary.replace(request)
    deadline=time.monotonic()+4
    while time.monotonic()<deadline:
        try:status=json.loads((directory/'status.json').read_text())
        except (OSError,ValueError):status={}
        if status.get('run_id')==data['run_id'] and status.get('configured_fps')==fps:
            print('Vision detector PID %d: %.1f FPS (model reused)'%(data['pid'],fps));return
        time.sleep(.1)
    raise SystemExit('Frame-rate change not acknowledged; inspect detector status')


def stop(data):
    if not data or not alive(data):
        print('Vision detector is stopped');return
    os.kill(data['pid'],signal.SIGTERM)
    deadline=time.monotonic()+15
    while time.monotonic()<deadline and alive(data):time.sleep(.1)
    if alive(data):raise SystemExit('Detector did not stop in 15 s; inspect its log (no forced kill was sent)')
    print('Vision detector stopped normally. '+data['run_dir'])


def ensure_relay():
    port=read_config()['relay_port']
    def up():
        try:
            with socket.create_connection(('127.0.0.1',port),timeout=.5) as conn:
                conn.sendall(b'L3PNG')
                return conn.recv(6,socket.MSG_WAITALL)==b'L3PONG'
        except OSError:return False
    if up():return
    with open(ROOT/'logs/relay.log','ab') as log:
        p=subprocess.Popen(['/usr/bin/python3','-Bu',str(ROOT/'scripts/relay.py')],
            stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    for _ in range(50):
        if up():return
        if p.poll() is not None:break
        time.sleep(.1)
    raise SystemExit('RTSP relay unavailable; inspect logs/relay.log')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('command',choices=['start','ensure','set-fps','stop','status','relay'])
    p.add_argument('--fps',type=float)
    p.add_argument('--duration',type=float,default=0)
    p.add_argument('--startup-timeout',type=float,default=120,help='Allow cold CUDA/engine initialization without premature termination')
    p.add_argument('--name',help='Optional run directory name')
    a=p.parse_args()
    if not math.isfinite(a.startup_timeout) or not 5<=a.startup_timeout<=180:p.error('startup timeout must be 5..180 seconds')
    if a.fps is not None and (not math.isfinite(a.fps) or not .1<=a.fps<=60):p.error('--fps must be .1..60')
    if a.command=='set-fps' and a.fps is None:p.error('set-fps requires --fps')
    (ROOT/'results').mkdir(exist_ok=True);(ROOT/'logs').mkdir(exist_ok=True)
    with open(str(ROOT/'results/manager.lock'),'a') as guard:
        fcntl.flock(guard,fcntl.LOCK_EX)
        data=load_runtime()
        if a.command=='stop':stop(data);return
        if a.command=='status':
            print(json.dumps(dict(running=bool(data and alive(data)),runtime=data),indent=2))
            if data:
                path=Path(data['run_dir'])/'status.json'
                if path.exists():print(path.read_text())
            return
        if a.command=='set-fps':change_fps(data,a.fps);return
        if a.command in ('start','ensure','relay'):
            ensure_relay()
            if a.command=='relay':return
        if data and alive(data):
            if a.command=='ensure':
                if a.fps is not None:change_fps(data,a.fps)
                else:print('Vision detector already running: PID %d'%data['pid'])
                return
            raise SystemExit('Vision detector already running; use set-fps to change its rate')
        name=a.name or time.strftime('live_%Y%m%d_%H%M%S')
        if not name or any(c not in 'abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-' for c in name):
            raise SystemExit('--name must contain only letters, digits, _ or -')
        directory=ROOT/'results'/name
        if directory.exists():raise SystemExit('Run directory already exists; use a new --name')
        directory.mkdir();run_id=uuid.uuid4().hex
        args=['bash',str(ROOT/'deployment/run_detector.sh'),'--run-dir',str(directory),'--run-id',run_id,
              '--duration',str(a.duration)]
        if a.fps is not None:args+=['--fps',str(a.fps)]
        console=ROOT/'logs'/(name+'.log')
        with open(str(console),'ab',buffering=0) as log:
            process=subprocess.Popen(args,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        current=identity(process.pid)
        data=dict(pid=process.pid,start_ticks=current[0],run_id=run_id,run_dir=str(directory),log=str(console))
        RUNTIME.write_text(json.dumps(data,indent=2))
        deadline=time.monotonic()+a.startup_timeout
        while time.monotonic()<deadline:
            if process.poll() is not None:raise SystemExit('Detector failed to start; see '+str(console))
            ready=directory/'ready.json'
            if ready.exists() and json.loads(ready.read_text()).get('run_id')==run_id:
                print('Vision detector running: PID %d\nLog: %s\nResults: %s' % (process.pid,console,directory))
                return
            time.sleep(.1)
        stop(data)
        raise SystemExit('No fresh detection within %.0f s; see %s'%(a.startup_timeout,console))


if __name__=='__main__':main()
