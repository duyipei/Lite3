#!/usr/bin/env python3
"""Read the existing wide RTSP stream; bounded latest-frame cache, no driver changes."""
from dataclasses import dataclass
from collections import deque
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
    source_pts_ms: object = None
    received_monotonic_ns: int = 0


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
        self.recent=deque(maxlen=120);self.claimed=0;self.overwritten=0;self.stale_dropped=0;self.last_stale=-1
        self.source_fps=0.;self.decoder_threads=None;self.last_read_ms=0.
        self.reconfigure=threading.Event()

    def request_decoder_threads(self,count):
        if not 1<=int(count)<=16:raise ValueError('Invalid decoder thread count')
        if int(count)!=self.config.get('decoder_threads',6):
            self.config['decoder_threads']=int(count);self.reconfigure.set()

    def start(self):
        if self.thread is not None:
            raise RuntimeError('Camera already started')
        self.thread = threading.Thread(target=self._capture, name='wide-rtsp-reader', daemon=True)
        self.thread.start()

    def _capture(self):
        while not self.stopping.is_set():
            cap = None
            try:
                hardware = self.config.get('camera_backend','ffmpeg') == 'gstreamer_nvdec'
                if hardware:
                    from nvdec_capture import NvdecCapture
                    cap = NvdecCapture(self.config)
                    self.decoder_threads = None
                else:
                    cap = cv2.VideoCapture(self.config['camera_url'], cv2.CAP_FFMPEG,
                    [cv2.CAP_PROP_OPEN_TIMEOUT_MSEC, int(self.config['camera_open_timeout_ms']),
                     cv2.CAP_PROP_READ_TIMEOUT_MSEC, int(self.config['camera_read_timeout_ms']),
                     cv2.CAP_PROP_N_THREADS,int(self.config.get('decoder_threads',6))])
                    if not cap.isOpened():
                        raise RuntimeError('Wide RTSP open failed')
                    self.source_fps=cap.get(cv2.CAP_PROP_FPS)
                    self.decoder_threads=cap.get(cv2.CAP_PROP_N_THREADS)
                while not self.stopping.is_set():
                    read_started=time.monotonic_ns()
                    if hardware:
                        image = cap.read()
                        if image is None:continue
                        ok = True
                        self.source_fps = cap.fps
                        pts = cap.source_pts_ms
                    else:
                        ok, image = cap.read()
                        pts=cap.get(cv2.CAP_PROP_POS_MSEC)
                    if not ok or image is None or image.dtype.name != 'uint8' or image.ndim != 3 or image.shape[2] != 3:
                        raise RuntimeError('Wide RTSP read failed')
                    received_ns=time.monotonic_ns();now=received_ns/1e9
                    self.last_read_ms=(received_ns-read_started)/1e6
                    with self.lock:
                        if self.latest is not None and self.latest.sequence>self.claimed:self.overwritten+=1
                        self.sequence += 1
                        self.first_received = self.first_received or now
                        self.last_received = now
                        self.height, self.width = image.shape[:2]
                        self.connected, self.error = True, ''
                        self.recent.append(received_ns)
                        self.latest = Frame(image, self.sequence, now, time.time_ns(),pts if pts is not None and pts>=0 else None,received_ns)
                    if self.reconfigure.is_set():break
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
                changing=self.reconfigure.is_set();self.reconfigure.clear()
                self.stopping.wait(.1 if changing else float(self.config['camera_reconnect_seconds']))

    def newer_than(self, sequence):
        with self.lock:
            sample = self.latest
            if sample is None or sample.sequence<=sequence:return None
            if time.monotonic_ns()/1e9-sample.received_monotonic>self.config['max_frame_age_seconds']:
                if self.last_stale!=sample.sequence:self.stale_dropped+=1;self.last_stale=sample.sequence
                return None
            self.claimed=sample.sequence
            return sample

    def status(self):
        now = time.monotonic()
        with self.lock:
            age = None if self.last_received is None else now-self.last_received
            span = 0 if self.first_received is None else self.last_received-self.first_received
            return dict(connected=self.connected and age is not None and age <= self.config['max_frame_age_seconds'],
                source=self.config['camera_url'], encoding='bgr8', width=self.width,height=self.height,
                received_frames=self.sequence, input_fps=(self.sequence-1)/span if span > 0 else 0,
                frame_age_seconds=age,reconnects=self.reconnects,read_errors=self.read_errors,error=self.error,
                camera_input_fps=self.source_fps,
                camera_receive_fps=(len(self.recent)-1)*1e9/(self.recent[-1]-self.recent[0]) if len(self.recent)>1 else 0.,
                decoder_threads=self.decoder_threads,decode_read_ms=self.last_read_ms,
                camera_backend=self.config.get('camera_backend','ffmpeg'),
                overwritten_frames=self.overwritten,stale_frames=self.stale_dropped,cache_capacity=1,
                source_timestamp_kind=('GStreamer buffer PTS' if self.config.get('camera_backend')=='gstreamer_nvdec'
                    else 'FFmpeg relative PTS via CAP_PROP_POS_MSEC')+'; not exposure UTC')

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
