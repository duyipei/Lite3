#!/usr/bin/env python3
"""Independent Lite3 wide camera COCO detector; publishes no controls or TF."""
import argparse
from array import array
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

# Must be set before camera/OpenCV initialization, including transitive imports.
os.environ.setdefault('OPENCV_FFMPEG_CAPTURE_OPTIONS','rtsp_transport;tcp|fflags;nobuffer|flags;low_delay')
import cv2
import numpy as np

from camera_adapter import LatestCamera
from latest_http import SnapshotServer, SnapshotStore
from jpeg_worker import LatestJpegWorker
from settings import ROOT, read_config
from tensorrt_inference import TensorRTModel
from yolo_processing import detect


class Metrics:
    def __init__(self):
        self.count=0;self.sums={};self.samples={};self.first=self.last=None
        self.recent=deque(maxlen=100)
        self.rss_start=self.rss_end=self.rss_peak=0
        self.cpu_start=time.process_time();self.wall_start=time.monotonic()

    def add(self, timing, now):
        self.count+=1;self.first=self.first or now;self.last=now;self.recent.append(now)
        for key,value in timing.items():
            self.sums[key]=self.sums.get(key,0)+value
            self.samples.setdefault(key,deque(maxlen=10000)).append(value)

    def fps(self):
        return (len(self.recent)-1)/(self.recent[-1]-self.recent[0]) if len(self.recent)>1 else 0.

    def summary(self):
        with open('/proc/self/status') as file:
            for line in file:
                if line.startswith('VmRSS:'):
                    self.rss_end=int(line.split()[1]);break
        self.rss_start=self.rss_start or self.rss_end;self.rss_peak=max(self.rss_peak,self.rss_end)
        return dict(processed_frames=self.count,actual_fps=self.fps(),
            mean_fps=(self.count-1)/(self.last-self.first) if self.count>1 else 0.,
            processing_span_seconds=self.last-self.first if self.first else 0.,
            means_ms={k:v/self.count for k,v in self.sums.items()} if self.count else {},
            p95_ms={k:float(np.percentile(v,95)) for k,v in self.samples.items()},
            percentile_sample_count=min(self.count,10000),
            rss_start_kib=self.rss_start,rss_end_kib=self.rss_end,rss_peak_kib=self.rss_peak,
            process_cpu_percent_one_core=100*(time.process_time()-self.cpu_start)/max(.001,time.monotonic()-self.wall_start))


class RosOutput:
    def __init__(self, frame_id):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
        from sensor_msgs.msg import CompressedImage
        from std_msgs.msg import String
        self.rclpy,self.String,self.CompressedImage=rclpy,String,CompressedImage
        rclpy.init(args=[])
        self.node=rclpy.create_node('patrol_vision_detector')
        self.executor=SingleThreadedExecutor();self.executor.add_node(self.node)
        qos=QoSProfile(depth=1,history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.BEST_EFFORT,durability=DurabilityPolicy.VOLATILE)
        self.detections=self.node.create_publisher(String,'/patrol/vision/detections',qos)
        self.image=self.node.create_publisher(CompressedImage,'/patrol/vision/image_annotated/compressed',qos)
        self.status=self.node.create_publisher(String,'/patrol/vision/status',qos)
        self.frame_id=frame_id

    def publish(self, result, jpeg):
        self.detections.publish(self.String(data=json.dumps(result,allow_nan=False)))
        if self.image.get_subscription_count():
            msg=self.CompressedImage()
            msg.header.stamp.sec=result['timestamp_ns']//1000000000
            msg.header.stamp.nanosec=result['timestamp_ns']%1000000000
            msg.header.frame_id=self.frame_id
            msg.format='bgr8; jpeg compressed bgr8'
            msg.data=array('B',jpeg)
            self.image.publish(msg)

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


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config')
    p.add_argument('--fps',type=float)
    p.add_argument('--duration',type=float,default=0,help='Stop after these seconds; 0 runs until signalled')
    p.add_argument('--run-dir',default=str(ROOT/'results/live'))
    p.add_argument('--run-id',default='foreground')
    a=p.parse_args()
    cfg=read_config(a.config)
    if a.fps is not None:
        if not np.isfinite(a.fps) or not .1<=a.fps<=60:p.error('--fps must be .1..60')
        cfg['inference_fps']=a.fps
    if not np.isfinite(a.duration) or a.duration<0:p.error('--duration must be finite and nonnegative')
    cv2.setNumThreads(1)
    (ROOT/'results').mkdir(exist_ok=True)
    lock=open(str(ROOT/'results/detector.lock'),'a')
    try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    except BlockingIOError:raise SystemExit('Another vision detector owns the deployment lock')
    run=Path(a.run_dir).resolve();run.mkdir(parents=True,exist_ok=True)
    logger=logging.getLogger('lite3_vision');logger.setLevel(logging.INFO)
    handler=RotatingFileHandler(str(run/'events.jsonl'),maxBytes=5*1024*1024,backupCount=2)
    handler.setFormatter(logging.Formatter('%(message)s'));logger.addHandler(handler)
    stop=threading.Event();camera=LatestCamera(cfg);store=SnapshotStore(max_age=1.)
    model=ros=server=encoder=None
    metrics=Metrics();skipped=last_sequence=empty_slots=errors=cuda_errors=0
    published_frames=0
    consecutive_invalid=0;exit_code=0;state='initializing';reason='requested_stop'
    started=time.monotonic();initial_monotonic=None
    def on_signal(signum,unused):
        nonlocal reason
        reason=signal.Signals(signum).name;stop.set()
    def report(current):
        measured=metrics.summary()
        encoded=encoder.status() if encoder is not None else {}
        measured['means_ms'].update(encoded.get('means_ms',{}))
        measured['p95_ms'].update(encoded.get('p95_ms',{}))
        return dict(state=current,run_id=a.run_id,pid=os.getpid(),
            timestamp_ns=time.time_ns(),uptime_seconds=time.monotonic()-started,
            configured_fps=cfg['inference_fps'],camera=camera.status(),
            metrics=measured,encoder=encoded,published_frames=published_frames,skipped_input_frames=skipped,empty_processing_slots=empty_slots,
            inference_errors=errors,cuda_errors=cuda_errors,duplicate_frames_processed=0,
            timestamp_kind='RTSP decoded frame receive time; NOT exposure time')
    signal.signal(signal.SIGINT,on_signal);signal.signal(signal.SIGTERM,on_signal)
    try:
        if cfg['ros_enabled']:ros=RosOutput(cfg['frame_id'])
        # rclpy may install its own signal handler; keep cleanup in the main thread.
        signal.signal(signal.SIGINT,on_signal);signal.signal(signal.SIGTERM,on_signal)
        server=SnapshotServer(store,cfg['http_host'],cfg['http_port'])
        store.set_status(report('initializing'))
        model=TensorRTModel(cfg['engine'],int(cfg['warmup_iterations']))
        logger.info(json.dumps(dict(event='model_ready',bindings=model.metadata,engine=cfg['engine'])))
        encoder=LatestJpegWorker(cfg,store)
        camera.start()
        interval=1./cfg['inference_fps'];due=time.monotonic();heartbeat=due;log_due=due
        state='waiting_for_camera'
        while not stop.is_set():
            now=time.monotonic()
            completed=encoder.take_ready()
            if completed is not None:
                result,jpeg=completed
                if ros:ros.publish(result,jpeg)
                published_frames+=1
                state='running'
                if initial_monotonic is None:
                    initial_monotonic=now
                    atomic_json(run/'ready.json',dict(pid=os.getpid(),run_id=a.run_id))
                if published_frames==1 or published_frames%100==0:
                    (run/'latest.jpg').write_bytes(jpeg)
                    atomic_json(run/'latest_detections.json',result)
                logger.info(json.dumps(dict(event='detection',**result),allow_nan=False))
            if encoder.consecutive_errors>=3:raise RuntimeError(encoder.error)
            if a.duration and initial_monotonic is not None and now-initial_monotonic>=a.duration:
                reason='duration_complete';break
            if now>=heartbeat:
                request_path=run/'rate_request.json'
                if request_path.exists():
                    try:
                        request=json.loads(request_path.read_text())
                        rate=float(request['fps'])
                        if request.get('run_id')==a.run_id and np.isfinite(rate) and .1<=rate<=60 and rate!=cfg['inference_fps']:
                            cfg['inference_fps']=rate;interval=1./rate;due=now
                            logger.info(json.dumps(dict(event='fps_changed',fps=rate)))
                    except (ValueError,KeyError,TypeError,OSError):
                        pass
                status=report(state);store.set_status(status)
                atomic_json(run/'status.json',status)
                if ros:ros.heartbeat(status)
                heartbeat=now+1
                if now>=log_due:
                    logger.info(json.dumps(dict(event='status',**status),allow_nan=False))
                    log_due=now+cfg['log_every_seconds']
            if now<due:
                stop.wait(min(.02,due-now));continue
            frame=camera.newer_than(last_sequence)
            if frame is None:
                empty_slots+=1
                if not camera.status()['connected']:
                    state='camera_disconnected';store.invalidate()
                    stop.wait(.05)
                else:
                    # A camera slightly slower than the configured rate must
                    # not lose a whole processing slot while its next frame is
                    # arriving. Wait briefly and retain the due slot.
                    stop.wait(.003)
                continue
            due=now+interval
            skipped+=max(0,frame.sequence-last_sequence-1);last_sequence=frame.sequence
            pipeline_start=time.perf_counter()
            try:
                detections,timing=detect(model,frame.image,cfg['confidence_threshold'],cfg['nms_iou_threshold'],int(cfg['max_detections']))
                consecutive_invalid=0
            except ValueError as error:
                errors+=1;consecutive_invalid+=1;store.invalidate()
                logger.error(json.dumps(dict(event='invalid_frame_or_output',error=str(error))))
                if consecutive_invalid>=3:raise
                continue
            except Exception:
                errors+=1;cuda_errors+=1;store.invalidate();raise
            # Drop results that became stale during a long inference, too.
            if time.monotonic()-frame.received_monotonic>cfg['max_frame_age_seconds']:
                empty_slots+=1;continue
            metrics.add(timing,time.monotonic())
            encoder.submit(frame,detections,timing,metrics.fps(),a.run_id,pipeline_start)
    except BaseException as error:
        exit_code=1;state='error';reason=type(error).__name__+': '+str(error)
        logger.exception(json.dumps(dict(event='fatal_error',error=reason)))
        print(reason,flush=True)
    finally:
        stop.set();store.invalidate()
        for resource in (camera,encoder,model,ros,server):
            if resource is not None:
                try:resource.close()
                except Exception as error:
                    exit_code=1
                    if resource is model:cuda_errors+=1
                    logger.exception(json.dumps(dict(event='cleanup_error',error=str(error))))
        final=report('stopped' if exit_code==0 else 'error')
        final.update(stop_reason=reason,exit_code=exit_code,cuda_resources_released=bool(model is None or model.resources_released))
        atomic_json(run/'summary.json',final);atomic_json(run/'status.json',final)
        logger.info(json.dumps(dict(event='shutdown',**final),allow_nan=False));handler.close()
        print(json.dumps(final,allow_nan=False),flush=True)
        lock.close()
    return exit_code


if __name__=='__main__':raise SystemExit(main())
