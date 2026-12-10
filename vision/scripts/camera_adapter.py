#!/usr/bin/env python3
"""Read the existing wide RTSP stream; bounded latest-frame cache, no driver changes."""
from dataclasses import dataclass
import os
import threading
import time

os.environ.setdefault('OPENCV_FFMPEG_CAPTURE_OPTIONS', 'rtsp_transport;tcp|fflags;nobuffer|flags;low_delay')
import cv2


@dataclass(frozen=True)
class Frame:
    image: object
    sequence: int
    received_monotonic: float
    timestamp_ns: int


class LatestCamera:
    def __init__(self, config):
        self.config = config
        self.lock = threading.Lock()
        self.stopping = threading.Event()
        self.latest = None
        self.thread = None
        self.sequence = self.reconnects = self.read_errors = 0
        self.connected = False
        self.error = 'connecting'
        self.first_received = self.last_received = None
        self.width = self.height = 0

    def start(self):
        if self.thread is not None:
            raise RuntimeError('Camera already started')
        self.thread = threading.Thread(target=self._capture, name='wide-rtsp-reader', daemon=True)
        self.thread.start()

    def _capture(self):
        while not self.stopping.is_set():
            cap = None
            try:
                cap = cv2.VideoCapture(self.config['camera_url'], cv2.CAP_FFMPEG,
                    [cv2.CAP_PROP_OPEN_TIMEOUT_MSEC, int(self.config['camera_open_timeout_ms']),
                     cv2.CAP_PROP_READ_TIMEOUT_MSEC, int(self.config['camera_read_timeout_ms'])])
                if not cap.isOpened():
                    raise RuntimeError('Wide RTSP open failed')
                while not self.stopping.is_set():
                    ok, image = cap.read()
                    if not ok or image is None or image.dtype.name != 'uint8' or image.ndim != 3 or image.shape[2] != 3:
                        raise RuntimeError('Wide RTSP read failed')
                    now = time.monotonic()
                    with self.lock:
                        self.sequence += 1
                        self.first_received = self.first_received or now
                        self.last_received = now
                        self.height, self.width = image.shape[:2]
                        self.connected, self.error = True, ''
                        self.latest = Frame(image, self.sequence, now, time.time_ns())
            except Exception as error:
                with self.lock:
                    self.read_errors += 1
                    self.error = str(error)
            finally:
                if cap is not None:
                    cap.release()
                with self.lock:
                    self.latest = None
                    self.connected = False
            if not self.stopping.is_set():
                self.reconnects += 1
                self.stopping.wait(float(self.config['camera_reconnect_seconds']))

    def newer_than(self, sequence):
        with self.lock:
            sample = self.latest
        if (sample is None or sample.sequence <= sequence or
                time.monotonic() - sample.received_monotonic > self.config['max_frame_age_seconds']):
            return None
        return sample

    def status(self):
        now = time.monotonic()
        with self.lock:
            age = None if self.last_received is None else now-self.last_received
            span = 0 if self.first_received is None else self.last_received-self.first_received
            return dict(connected=self.connected and age is not None and age <= self.config['max_frame_age_seconds'],
                source=self.config['camera_url'], encoding='bgr8', width=self.width,height=self.height,
                received_frames=self.sequence, input_fps=(self.sequence-1)/span if span > 0 else 0,
                frame_age_seconds=age,reconnects=self.reconnects,read_errors=self.read_errors,error=self.error)

    def close(self):
        self.stopping.set()
        if self.thread is not None:
            self.thread.join(timeout=(self.config['camera_open_timeout_ms'] + self.config['camera_read_timeout_ms'])/1000+2)
            if self.thread.is_alive():
                raise RuntimeError('RTSP reader exceeded configured shutdown timeout')


def main():
    """Raw stream preview/probe using exactly the same capture adapter."""
    import argparse
    import json
    from pathlib import Path
    import signal
    from settings import read_config
    from latest_http import SnapshotStore, SnapshotServer
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config')
    parser.add_argument('--seconds',type=float,default=30)
    parser.add_argument('--output',required=True)
    parser.add_argument('--serve',action='store_true',help='Serve raw JPEG for the VM viewer')
    args=parser.parse_args()
    cfg=read_config(args.config);cv2.setNumThreads(1)
    camera=LatestCamera(cfg);store=SnapshotStore();server=None
    out=Path(args.output);out.mkdir(parents=True,exist_ok=True)
    signal.signal(signal.SIGINT,lambda *a:camera.stopping.set())
    signal.signal(signal.SIGTERM,lambda *a:camera.stopping.set())
    started=time.monotonic();last=0;times=[]
    try:
        camera.start()
        if args.serve:server=SnapshotServer(store,cfg['http_host'],cfg['http_port'])
        while not camera.stopping.is_set() and time.monotonic()-started<args.seconds:
            frame=camera.newer_than(last)
            store.set_status(dict(state='raw_camera_probe',camera=camera.status()))
            if frame is None:
                camera.stopping.wait(.005);continue
            last=frame.sequence;times.append(frame.received_monotonic)
            if len(times)==1:cv2.imwrite(str(out/'wide_raw.jpg'),frame.image)
            if args.serve:
                image=frame.image
                if image.shape[1]>cfg['preview_width']:
                    image=cv2.resize(image,(int(cfg['preview_width']),round(image.shape[0]*cfg['preview_width']/image.shape[1])))
                ok,jpeg=cv2.imencode('.jpg',image,[cv2.IMWRITE_JPEG_QUALITY,int(cfg['jpeg_quality'])])
                if ok:store.update(jpeg.tobytes(),dict(sequence=last,width=frame.image.shape[1],height=frame.image.shape[0],fps=0),frame.received_monotonic)
    finally:
        camera.close()
        if server:server.close()
        report=dict(camera=camera.status(),duration_seconds=time.monotonic()-started,
            observed_frames=len(times),observed_fps=(len(times)-1)/(times[-1]-times[0]) if len(times)>1 else 0,
            physical_exposure_latency='not measurable without exposure timestamps')
        (out/'camera_probe.json').write_text(json.dumps(report,indent=2));print(json.dumps(report))


if __name__=='__main__':main()
