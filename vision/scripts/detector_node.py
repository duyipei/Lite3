#!/usr/bin/env python3
"""Independent Lite3 wide camera COCO detector; publishes no controls or TF."""
import argparse
from collections import deque
import fcntl
import json
import logging
from logging.handlers import RotatingFileHandler
import os
from pathlib import Path
import signal
import threading
import time
import hashlib
import subprocess

import cv2
import numpy as np

from camera_adapter import LatestCamera
from results_feed import Feed
from publication_worker import LatestPublicationWorker
from settings import ROOT, read_config
from tensorrt_inference import TensorRTModel
from yolo_processing import detect


class Metrics:
    def __init__(self):
        self.count=0;self.sums={};self.samples={};self.first=self.last=None
        self.recent=deque(maxlen=100)
        self.rss_start=self.rss_end=self.rss_peak=0
        self.cpu_start=time.process_time();self.wall_start=time.monotonic()
        self.percentile_ns=0;self.percentiles={'p95_ms':{},'p99_ms':{}}

    def add(self, timing, now):
        self.count+=1;self.first=self.first or now;self.last=now;self.recent.append(now)
        for key,value in timing.items():
            self.sums[key]=self.sums.get(key,0)+value
            self.samples.setdefault(key,deque(maxlen=10000)).append(value)

    def fps(self):
        return (len(self.recent)-1)/(self.recent[-1]-self.recent[0]) if len(self.recent)>1 else 0.

    def summary(self):
        if time.monotonic_ns()-self.percentile_ns>5_000_000_000:
            self.percentiles={key:{k:float(np.percentile(v,q)) for k,v in self.samples.items()} for key,q in [('p95_ms',95),('p99_ms',99)]}
            self.percentile_ns=time.monotonic_ns()
        with open('/proc/self/status') as file:
            for line in file:
                if line.startswith('VmRSS:'):
                    self.rss_end=int(line.split()[1]);break
        self.rss_start=self.rss_start or self.rss_end;self.rss_peak=max(self.rss_peak,self.rss_end)
        return dict(processed_frames=self.count,actual_fps=self.fps(),
            mean_fps=(self.count-1)/(self.last-self.first) if self.count>1 else 0.,
            processing_span_seconds=self.last-self.first if self.first else 0.,
            means_ms={k:v/self.count for k,v in self.sums.items()} if self.count else {},
            **self.percentiles,
            percentile_sample_count=min(self.count,10000),
            rss_start_kib=self.rss_start,rss_end_kib=self.rss_end,rss_peak_kib=self.rss_peak,
            process_cpu_percent_one_core=100*(time.process_time()-self.cpu_start)/max(.001,time.monotonic()-self.wall_start))


class RosOutput:
    def __init__(self, frame_id):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
        from std_msgs.msg import String
        self.rclpy,self.String=rclpy,String
        rclpy.init(args=[])
        self.node=rclpy.create_node('patrol_vision_detector')
        self.executor=SingleThreadedExecutor();self.executor.add_node(self.node)
        qos=QoSProfile(depth=1,history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.BEST_EFFORT,durability=DurabilityPolicy.VOLATILE)
        self.detections=self.node.create_publisher(String,'/patrol/vision/detections',qos)
        self.status=self.node.create_publisher(String,'/patrol/vision/status',qos)
        self.frame_id=frame_id

    def publish(self, result):
        self.detections.publish(self.String(data=json.dumps(result,allow_nan=False)))
    def heartbeat(self, status):
        self.status.publish(self.String(data=json.dumps(status,allow_nan=False)))
        self.executor.spin_once(timeout_sec=0)

    def close(self):
        self.executor.remove_node(self.node);self.executor.shutdown()
        self.node.destroy_node()
        if self.rclpy.ok():self.rclpy.shutdown()


def atomic_json(path, value):
    temporary=path.with_suffix('.tmp')
    temporary.write_text(json.dumps(value,indent=2,allow_nan=False))
    temporary.replace(path)


def result_for(frame,run_id,detections,timing,fps):
    h,w=frame.image.shape[:2]
    meta=frame.meta
    return dict(run_id=run_id,stream_id=meta['stream_id'],camera_id=meta['camera_id'],
                source_ns=meta['source_ns'],source_pts_ns=meta['source_pts_ns'],
                sequence=meta['sequence'],width=w,height=h,timestamp_ns=frame.timestamp_ns,
                generated_ns=time.time_ns(),generated_mono_ns=time.monotonic_ns(),
                detections=detections,timings=timing,fps=fps)


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--fps',type=float)
    p.add_argument('--duration',type=float,default=0)
    p.add_argument('--run-dir',default=str(ROOT/'results/live'))
    p.add_argument('--run-id',default='foreground')
    a=p.parse_args()
    cfg=read_config()
    fps=cfg['inference_fps'] if a.fps is None else a.fps
    if not .1<=fps<=60:p.error('Invalid FPS')
    cfg['inference_fps']=fps
    cv2.setNumThreads(1)
    (ROOT/'results').mkdir(exist_ok=True)
    with open(ROOT/'results/detector.lock','a') as guard:
        fcntl.flock(guard,fcntl.LOCK_EX|fcntl.LOCK_NB)
        run_detector(a,cfg,fps)


def run_detector(a,cfg,fps):
    run=Path(a.run_dir).resolve()
    run.mkdir(parents=True,exist_ok=True)
    logger=logging.getLogger('lite3_vision')
    logger.setLevel(logging.INFO)
    logger.addHandler(RotatingFileHandler(run/'events.jsonl',maxBytes=5242880,backupCount=2))
    atomic_json(run/'loaded_artifacts.json',dict(config=cfg,source_sha256={
        f.name:hashlib.sha256(f.read_bytes()).hexdigest() for f in Path(__file__).parent.glob('*.py')}))
    metrics=Metrics()
    stop=threading.Event()
    camera=LatestCamera(cfg)
    ros=model=publisher=None
    feed=Feed(cfg['http_port'])
    feed.start()
    last_log=0.
    def publish(result):
        nonlocal last_log
        if time.monotonic_ns()-result['source_ns']>cfg['max_result_age_seconds']*1e9:return
        feed.publish(result)
        if ros:ros.publish(result)
        logger.info(json.dumps(dict(event='detection',**result),allow_nan=False))
        if time.monotonic()-last_log>=1:
            atomic_json(run/'latest_detections.json',result)
            last_log=time.monotonic()
    try:
        ntp=subprocess.check_output(['timedatectl','show','-p','NTPSynchronized','--value'],
                                    timeout=2,text=True).strip()=='yes'
    except (OSError,subprocess.SubprocessError):ntp=False
    def status(state):
        cam=camera.status()
        pub=publisher.status() if publisher else {}
        info=dict(state=state,run_id=a.run_id,pid=os.getpid(),timestamp_ns=time.time_ns(),
                  configured_fps=fps,inference_fps=metrics.fps() if state=='running' else 0,
                  camera=cam,metrics=metrics.summary(),publication=pub,
                  camera_receive_fps=cam['camera_receive_fps'],camera_input_fps=cam['camera_input_fps'],
                  ntp_synchronized=ntp,published_frames=pub.get('published_frames',0),
                  output_fps=pub.get('output_fps',0.),dropped_frames=dict(
                      camera_overwrites=cam['overwritten_frames'],stale_input=cam['stale_frames'],
                      publication_overwrites=pub.get('dropped_pending_frames',0)))
        feed.status=info
        atomic_json(run/'status.json',info)
        if state!='running' or time.monotonic()-status.last_log>=cfg['log_every_seconds']:
            perf.info(json.dumps(info,allow_nan=False))
            status.last_log=time.monotonic()
        if ros:ros.heartbeat(info)
    status.last_log=0.
    perf=logging.getLogger('vision_metrics')
    perf.setLevel(logging.INFO)
    perf.addHandler(RotatingFileHandler(run/'performance.jsonl',maxBytes=5242880,backupCount=2))
    try:
        if cfg['ros_enabled']:ros=RosOutput(cfg['frame_id'])
        for sig in (signal.SIGTERM,signal.SIGINT):signal.signal(sig,lambda *_:stop.set())
        status('initializing')
        model=TensorRTModel(cfg['engine'],int(cfg['warmup_iterations']),cfg['cuda_preprocess'])
        publisher=LatestPublicationWorker(publish)
        camera.start()
        last=heartbeat=due=0
        ready=None
        while not stop.is_set():
            now=time.monotonic()
            if ready and a.duration and now-ready>=a.duration:break
            if now>=heartbeat:
                heartbeat=now+1
                request=run/'rate_request.json'
                if request.exists():
                    try:
                        change=json.loads(request.read_text())
                        rate=float(change['fps'])
                        if change['run_id']==a.run_id and .1<=rate<=60:fps=rate
                    except (ValueError,TypeError,OSError,KeyError):pass
                status('running' if ready and camera.status()['connected'] else 'waiting_for_camera')
            if now<due:
                stop.wait(min(.02,due-now))
                continue
            frame=camera.newer_than(last)
            if frame is None:
                stop.wait(.003)
                continue
            last=frame.sequence
            due=max(due+1/fps,now)
            detections,timing=detect(model,frame.image,cfg['confidence_threshold'],
                                      cfg['nms_iou_threshold'],int(cfg['max_detections']))
            metrics.add(timing,time.monotonic())
            result=result_for(frame,a.run_id,detections,timing,metrics.fps())
            result['frame_id']=cfg['frame_id']
            if (result['generated_mono_ns']-result['source_ns'])/1e9>cfg['max_result_age_seconds']:continue
            publisher.submit(result)
            if not ready:
                ready=now
                status('running')
                atomic_json(run/'ready.json',dict(pid=os.getpid(),run_id=a.run_id))
    finally:
        for resource in (camera,publisher,model,feed):
            if resource is not None:
                try:resource.close()
                except Exception:logger.exception('shutdown')
        try:status('stopped')
        finally:
            if ros:ros.close()
            for log in (perf,logger):
                for handler in list(log.handlers):
                    log.removeHandler(handler)
                    handler.close()


if __name__=='__main__':main()
