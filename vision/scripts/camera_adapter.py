#!/usr/bin/env python3
"""Read the existing wide RTSP stream; bounded latest-frame cache, no driver changes."""
from dataclasses import dataclass
from collections import deque
import threading
import time

@dataclass(frozen=True)
class Frame:
    image: object
    sequence: int
    received_monotonic: float
    timestamp_ns: int
    source_pts_ms: object = None
    received_monotonic_ns: int = 0
    meta: object = None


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
        self.source_fps=None;self.last_read_ms=0.
    def start(self):
        if self.thread is not None:
            raise RuntimeError('Camera already started')
        self.thread = threading.Thread(target=self._capture, name='wide-rtsp-reader', daemon=True)
        self.thread.start()

    def _capture(self):
        while not self.stopping.is_set():
            cap = None
            try:
                from nvdec_capture import NvdecCapture
                cap=NvdecCapture(self.config)
                while not self.stopping.is_set():
                    started=time.monotonic_ns()
                    image=cap.read()
                    if image is None:continue
                    received_ns=time.monotonic_ns()
                    now=received_ns/1e9
                    self.last_read_ms=(received_ns-started)/1e6
                    pts=cap.meta['source_pts_ns']/1e6
                    with self.lock:
                        if self.latest is not None and self.latest.sequence>self.claimed:self.overwritten+=1
                        self.sequence += 1
                        self.first_received = self.first_received or now
                        self.last_received = now
                        self.height, self.width = image.shape[:2]
                        self.connected, self.error = True, ''
                        self.recent.append(received_ns)
                        self.latest = Frame(image, self.sequence, now, time.time_ns(),pts if pts is not None and pts>=0 else None,received_ns,cap.meta.copy())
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
                self.stopping.wait(self.config["camera_reconnect_seconds"])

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
                decode_read_ms=self.last_read_ms,
                camera_backend=self.config['camera_backend'],
                overwritten_frames=self.overwritten,stale_frames=self.stale_dropped,cache_capacity=1,
                source_timestamp_kind='RTSP access unit; not exposure UTC')

    def close(self):
        self.stopping.set()
        if self.thread is not None:
            self.thread.join(timeout=(self.config['camera_open_timeout_ms'] + self.config['camera_read_timeout_ms'])/1000+2)
            if self.thread.is_alive():
                raise RuntimeError('RTSP reader exceeded configured shutdown timeout')
