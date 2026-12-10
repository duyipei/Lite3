#!/usr/bin/env python3
"""VM JPEG viewer. Owns only its SSH tunnel; no robot process control."""
import argparse
from collections import deque
import json
from pathlib import Path
import signal
import subprocess
import time

import cv2
import numpy as np


from preview_client import SnapshotClient as Viewer, tunnel


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--robot',help='Reachable SSH user@host, required unless --local-port is set')
    p.add_argument('--key')
    p.add_argument('--port',type=int,default=8765,help='Robot loopback HTTP port')
    p.add_argument('--local-port',type=int,help='Use an existing tunnel (tests)')
    p.add_argument('--seconds',type=float,default=0)
    p.add_argument('--headless',action='store_true')
    p.add_argument('--output',help='Save viewer metrics and last JPEG in this directory')
    p.add_argument('--poll-fps',type=float,default=30)
    p.add_argument('--slow-seconds',type=float,default=0,help='Deliberately slow consumer test')
    a=p.parse_args()
    if not a.local_port and not a.robot:p.error('--robot is required')
    if not .1<=a.poll_fps<=30 or a.seconds<0 or a.slow_seconds<0:p.error('Invalid timing option')
    cv2.setNumThreads(1)
    port,ssh_process = (a.local_port,None) if a.local_port else tunnel(a.robot,a.key,a.port)
    viewer = Viewer(port,a.poll_fps,slow_seconds=a.slow_seconds)
    def stop(*unused):viewer.stopping.set()
    signal.signal(signal.SIGINT,stop);signal.signal(signal.SIGTERM,stop)
    started=time.monotonic();last=-1;displayed=0;times=deque(maxlen=100);first_display=last_display=None;last_image=None
    window='Lite3 wide camera - YOLO11n (q / Esc to close)'
    app=widget=None
    try:
        if not a.headless:
            from PyQt5 import QtCore,QtGui,QtWidgets
            class Window(QtWidgets.QLabel):
                def keyPressEvent(self,event):
                    if event.key() in (QtCore.Qt.Key_Q,QtCore.Qt.Key_Escape):self.close()
                    else:super().keyPressEvent(event)
            app=QtWidgets.QApplication([])
            widget=Window();widget.setWindowTitle(window);widget.resize(960,540)
            widget.setAlignment(QtCore.Qt.AlignCenter);widget.setStyleSheet('background: black;')
            widget.show()
            def show(frame):
                rgb=cv2.cvtColor(frame,cv2.COLOR_BGR2RGB)
                qimage=QtGui.QImage(rgb.data,rgb.shape[1],rgb.shape[0],rgb.strides[0],QtGui.QImage.Format_RGB888).copy()
                widget.setPixmap(QtGui.QPixmap.fromImage(qimage).scaled(widget.size(),QtCore.Qt.KeepAspectRatio,QtCore.Qt.SmoothTransformation))
        viewer.start()
        while not viewer.stopping.is_set() and (not a.seconds or time.monotonic()-started<a.seconds):
            now=time.monotonic()
            with viewer.lock:
                packet,error=viewer.latest,viewer.error
            if packet is not None and now-packet['received_monotonic']+packet['age_seconds'] <= viewer.max_age and (packet['run_id'],packet['sequence']) != last:
                frame=cv2.imdecode(np.frombuffer(packet['jpeg'],np.uint8),cv2.IMREAD_COLOR)
                if frame is None:raise ValueError('Invalid JPEG')
                last=(packet['run_id'],packet['sequence']);age=packet['age_seconds']
                displayed += 1;times.append(now);first_display=first_display or now;last_display=now
                fps=(len(times)-1)/(times[-1]-times[0]) if len(times)>1 else 0
                frame=frame.copy()
                cv2.putText(frame,'Viewer %.1f FPS | receive age <= %.0f ms' % (fps,age*1000),
                    (8,frame.shape[0]-12),cv2.FONT_HERSHEY_SIMPLEX,.55,(0,255,255),1,cv2.LINE_AA)
                last_image=frame
                if not a.headless:
                    show(frame)
                    if a.output and displayed==5:
                        directory=Path(a.output);directory.mkdir(parents=True,exist_ok=True)
                        app.processEvents();widget.grab().save(str(directory/'window.png'))
            elif packet is None or now-packet['received_monotonic']+packet['age_seconds']>viewer.max_age:
                if not a.headless:
                    blank=np.zeros((540,960,3),np.uint8)
                    cv2.putText(blank,'Waiting for fresh camera frames / reconnecting', (25,260),
                        cv2.FONT_HERSHEY_SIMPLEX,.7,(0,190,255),1,cv2.LINE_AA)
                    show(blank)
            if not a.headless:
                app.processEvents()
                if not widget.isVisible():break
            viewer.stopping.wait(.01)
            if ssh_process is not None and ssh_process.poll() is not None:
                raise RuntimeError('SSH tunnel disconnected; detector continues independently')
    finally:
        viewer.close()
        if widget is not None:widget.close();app.processEvents()
        if ssh_process is not None:
            ssh_process.terminate()
            try:ssh_process.wait(timeout=3)
            except subprocess.TimeoutExpired:ssh_process.kill();ssh_process.wait()
            ssh_process.stderr.close()
        duration=time.monotonic()-started
        report=dict(duration_seconds=duration,displayed=displayed,received=viewer.received,
            display_fps=(displayed-1)/(last_display-first_display) if displayed>1 else 0,
            stale_rejected=viewer.stale,duplicates_rejected=viewer.duplicates,network_errors=viewer.errors,
            samples=list(viewer.samples),headless=a.headless)
        if a.output:
            directory=Path(a.output);directory.mkdir(parents=True,exist_ok=True)
            (directory/'viewer.json').write_text(json.dumps(report,indent=2))
            if last_image is not None:cv2.imwrite(str(directory/'viewer.jpg'),last_image)
        print(json.dumps({k:v for k,v in report.items() if k!='samples'}))


if __name__=='__main__':main()
