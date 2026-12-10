"""CPU-only latest-frame JPEG worker. No CUDA objects enter this thread."""
from collections import deque
import threading
import time

import cv2
import numpy as np

from yolo_processing import annotate


class LatestJpegWorker:
    def __init__(self,config,store):
        self.config,self.store=config,store
        self.condition=threading.Condition();self.stopping=False
        self.pending=self.ready=None
        self.encoded=self.dropped=self.stale=self.errors=self.consecutive_errors=0
        self.error='';self.first=self.last=None
        self.sums={};self.samples={}
        self.thread=threading.Thread(target=self._run,name='latest-jpeg-encoder',daemon=True)
        self.thread.start()

    def submit(self,frame,detections,timing,fps,run_id,pipeline_start):
        with self.condition:
            if self.stopping:return
            if self.pending is not None:self.dropped+=1
            self.pending=(frame,detections,dict(timing),fps,run_id,pipeline_start)
            self.condition.notify()

    def take_ready(self):
        with self.condition:
            item,self.ready=self.ready,None
            return item

    def _run(self):
        while True:
            with self.condition:
                self.condition.wait_for(lambda:self.pending is not None or self.stopping)
                if self.stopping:return
                job,self.pending=self.pending,None
            frame,detections,timing,fps,run_id,started=job
            if time.monotonic()-frame.received_monotonic>self.config['max_frame_age_seconds']:
                with self.condition:self.stale+=1
                continue
            try:
                begin=time.perf_counter()
                annotated=annotate(frame.image,detections,fps,timing,int(self.config['preview_width']))
                ok,data=cv2.imencode('.jpg',annotated,[cv2.IMWRITE_JPEG_QUALITY,int(self.config['jpeg_quality'])])
                if not ok:raise RuntimeError('JPEG encoding failed')
                jpeg=data.tobytes()
                raw=frame.image
                if raw.shape[1]>int(self.config['preview_width']):
                    raw=cv2.resize(raw,(annotated.shape[1],annotated.shape[0]))
                ok,raw_data=cv2.imencode('.jpg',raw,[cv2.IMWRITE_JPEG_QUALITY,int(self.config['jpeg_quality'])])
                if not ok:raise RuntimeError('Raw JPEG encoding failed')
                raw_jpeg=raw_data.tobytes();now=time.monotonic()
                timing.update(render_encode_ms=(time.perf_counter()-begin)*1000,
                    pipeline_ms=(time.perf_counter()-started)*1000,
                    receive_to_result_ms=(now-frame.received_monotonic)*1000)
                result=dict(sequence=frame.sequence,run_id=run_id,timestamp_ns=frame.timestamp_ns,
                    timestamp_kind='rtsp_decode_receive_time_not_exposure',camera_id=self.config['camera_id'],
                    frame_id=self.config['frame_id'],width=frame.image.shape[1],height=frame.image.shape[0],
                    annotated_width=annotated.shape[1],annotated_height=annotated.shape[0],fps=fps,
                    detections=detections,timings=timing)
                with self.condition:
                    if self.stopping:return
                    if now-frame.received_monotonic>self.config['max_frame_age_seconds']:
                        self.stale+=1;continue
                    self.encoded+=1;self.first=self.first or now;self.last=now
                    for key in ('render_encode_ms','pipeline_ms','receive_to_result_ms'):
                        self.sums[key]=self.sums.get(key,0)+timing[key]
                        self.samples.setdefault(key,deque(maxlen=10000)).append(timing[key])
                    self.consecutive_errors=0;self.error=''
                    self.store.update(jpeg,result,frame.received_monotonic,raw_jpeg=raw_jpeg)
                    self.ready=(result,jpeg)
            except Exception as error:
                with self.condition:
                    self.errors+=1;self.consecutive_errors+=1;self.error=str(error)
                self.store.invalidate()

    def status(self):
        with self.condition:
            return dict(encoded_frames=self.encoded,dropped_pending_frames=self.dropped,stale_frames=self.stale,
                errors=self.errors,consecutive_errors=self.consecutive_errors,error=self.error,
                output_fps=(self.encoded-1)/(self.last-self.first) if self.encoded>1 else 0.,
                means_ms={k:v/self.encoded for k,v in self.sums.items()} if self.encoded else {},
                p95_ms={k:float(np.percentile(v,95)) for k,v in self.samples.items()},
                percentile_sample_count=min(self.encoded,10000))

    def close(self):
        with self.condition:self.stopping=True;self.pending=None;self.condition.notify_all()
        self.thread.join(timeout=2)
        if self.thread.is_alive():raise RuntimeError('JPEG encoder did not stop')
        with self.condition:self.ready=None
