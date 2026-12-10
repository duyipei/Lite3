#!/usr/bin/env python3
"""VM integration check: close our Qt window via X11 WM_DELETE_WINDOW, then SIGINT detector."""
import argparse
import ctypes
import json
from pathlib import Path
import re
import subprocess
import time

ROOT=Path(__file__).resolve().parents[1]


def close_own_window(pid):
    windows=re.findall(r'0x[0-9a-f]+',subprocess.check_output(['xprop','-root','_NET_CLIENT_LIST']).decode())
    target=None
    for window in windows:
        properties=subprocess.check_output(['xprop','-id',window,'_NET_WM_PID','_NET_WM_NAME'],stderr=subprocess.DEVNULL).decode()
        if re.search(r'_NET_WM_PID\(CARDINAL\) = %d\b'%pid,properties) and 'Lite3 wide camera - YOLO11n' in properties:
            target=int(window,16);break
    if target is None:raise RuntimeError('Did not find the window belonging to this test viewer')
    class Data(ctypes.Union):
        _fields_=[('b',ctypes.c_char*20),('s',ctypes.c_short*10),('l',ctypes.c_long*5)]
    class ClientEvent(ctypes.Structure):
        _fields_=[('type',ctypes.c_int),('serial',ctypes.c_ulong),('send_event',ctypes.c_int),
            ('display',ctypes.c_void_p),('window',ctypes.c_ulong),('message_type',ctypes.c_ulong),
            ('format',ctypes.c_int),('data',Data)]
    class Event(ctypes.Union):
        _fields_=[('client',ClientEvent),('pad',ctypes.c_long*24)]
    x=ctypes.CDLL('libX11.so.6')
    x.XOpenDisplay.argtypes=[ctypes.c_char_p];x.XOpenDisplay.restype=ctypes.c_void_p
    x.XInternAtom.argtypes=[ctypes.c_void_p,ctypes.c_char_p,ctypes.c_int];x.XInternAtom.restype=ctypes.c_ulong
    x.XSendEvent.argtypes=[ctypes.c_void_p,ctypes.c_ulong,ctypes.c_int,ctypes.c_long,ctypes.POINTER(Event)]
    x.XFlush.argtypes=[ctypes.c_void_p];x.XCloseDisplay.argtypes=[ctypes.c_void_p]
    display=x.XOpenDisplay(None)
    if not display:raise RuntimeError('Cannot open the current X11 display')
    try:
        event=Event();event.client.type=33;event.client.send_event=1;event.client.display=display
        event.client.window=target;event.client.message_type=x.XInternAtom(display,b'WM_PROTOCOLS',False)
        event.client.format=32;event.client.data.l[0]=x.XInternAtom(display,b'WM_DELETE_WINDOW',False)
        if not x.XSendEvent(display,target,False,0,ctypes.byref(event)):raise RuntimeError('XSendEvent failed')
        x.XFlush(display)
    finally:x.XCloseDisplay(display)
    return hex(target)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--robot',required=True)
    p.add_argument('--name',default='window_close_sigint')
    p.add_argument('--output',required=True)
    a=p.parse_args()
    if not re.fullmatch(r'[A-Za-z0-9_.-]+@[A-Za-z0-9_.-]+',a.robot):p.error('Invalid robot')
    if not re.fullmatch(r'[A-Za-z0-9_-]+',a.name):p.error('Invalid run name')
    out=Path(a.output);out.mkdir(parents=True,exist_ok=True)
    base=['ssh','-o','BatchMode=yes','-o','ConnectTimeout=7',a.robot]
    control='bash /home/ysc/lite3_vision/deployment/vision.sh '
    def remote(script):
        return json.loads(subprocess.check_output(base+['python3 -'],input=script.encode(),timeout=15))
    def snapshot():
        return remote("import urllib.request,json; print(json.dumps(json.load(urllib.request.urlopen('http://127.0.0.1:8765/status',timeout=2))))")
    viewer=None;report={};started=False
    try:
        subprocess.run(base+[control+'start --name '+a.name],check=True,timeout=40);started=True
        with open(str(out/'viewer_console.log'),'wb') as log:
            viewer=subprocess.Popen(['bash',str(ROOT/'deployment/view.sh'),'--robot',a.robot,'--seconds','60','--output',str(out)],stdout=log,stderr=subprocess.STDOUT)
            deadline=time.monotonic()+25
            while time.monotonic()<deadline and not (out/'window.png').exists():
                if viewer.poll() is not None:raise RuntimeError('Viewer exited before displaying frames')
                time.sleep(.1)
            if not (out/'window.png').exists():raise TimeoutError('No actual GUI frames')
            report['before_window_close']=snapshot()
            report['closed_window']=close_own_window(viewer.pid)
            report['viewer_exit_code']=viewer.wait(timeout=5)
        time.sleep(2)
        report['after_window_close']=snapshot()
        assert report['viewer_exit_code']==0
        assert report['after_window_close']['state']=='running'
        assert report['after_window_close']['metrics']['processed_frames']>report['before_window_close']['metrics']['processed_frames']
        remote("import json,os,signal; from pathlib import Path; d=json.loads(Path('/home/ysc/lite3_vision/results/runtime.json').read_text()); assert Path(d['run_dir']).name==%r; assert d['run_id'].encode() in Path('/proc/%%d/cmdline'%%d['pid']).read_bytes(); os.kill(d['pid'],signal.SIGINT); print('true')" % a.name)
        deadline=time.monotonic()+15
        while time.monotonic()<deadline:
            summary=remote("import json; from pathlib import Path; p=Path('/home/ysc/lite3_vision/results/%s/summary.json'); print(p.read_text() if p.exists() else 'null')"%a.name)
            if summary is not None:break
            time.sleep(.2)
        else:raise TimeoutError('SIGINT cleanup timeout')
        report['shutdown']=summary
        assert summary['exit_code']==0 and summary['cuda_resources_released'] and summary['stop_reason']=='SIGINT'
        report['passed']=True
    except BaseException as error:
        report.update(passed=False,error=repr(error));raise
    finally:
        if viewer is not None and viewer.poll() is None:viewer.terminate();viewer.wait(timeout=5)
        if started:
            current=remote("import json; from pathlib import Path; print(Path('/home/ysc/lite3_vision/results/runtime.json').read_text())")
            if Path(current['run_dir']).name==a.name:subprocess.run(base+[control+'stop'],check=True,timeout=20)
        (out/'window_close_report.json').write_text(json.dumps(report,indent=2));print(json.dumps(report))


if __name__=='__main__':main()
