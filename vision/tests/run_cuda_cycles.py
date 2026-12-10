#!/usr/bin/env python3
"""Jetson: exercise real CUDA model allocation/release and owning-thread checks."""
import argparse
import json
from pathlib import Path
import sys
import threading
import time

import cv2
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'))
from settings import read_config
from tensorrt_inference import TensorRTModel
from yolo_processing import detect,preprocess


def rss():
    for line in Path('/proc/self/status').read_text().splitlines():
        if line.startswith('VmRSS:'):return int(line.split()[1])


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--image',required=True)
    p.add_argument('--output',required=True)
    p.add_argument('--cycles',type=int,default=4)
    a=p.parse_args();cv2.setNumThreads(1)
    if not 1<=a.cycles<=20:p.error('--cycles must be 1..20')
    cfg=read_config();image=cv2.imread(a.image)
    if image is None:raise ValueError('Image decode failed')
    report=dict(cycles=[],failed_initialization_cleanup=False)
    try:TensorRTModel(str(ROOT/'models/nonexistent_engine_for_cleanup_test.engine'))
    except FileNotFoundError:report['failed_initialization_cleanup']=True
    else:raise AssertionError('Expected missing-engine initialization failure')
    for index in range(a.cycles):
        before=rss();started=time.monotonic()
        model=TensorRTModel(cfg['engine'],warmup=3)
        with model:
            tensor,_=preprocess(image)
            invalid=tensor.copy();invalid[0,0,0,0]=np.nan
            try:model.infer(invalid)
            except ValueError:pass
            else:raise AssertionError('Invalid tensor was accepted')
            wrong_thread=[]
            def attempt():
                try:model.infer(tensor)
                except RuntimeError as error:wrong_thread.append(str(error))
            thread=threading.Thread(target=attempt);thread.start();thread.join(timeout=3)
            assert len(wrong_thread)==1 and 'owning thread' in wrong_thread[0]
            samples=[]
            for _ in range(5):
                detections,timing=detect(model,image);samples.append(timing)
        assert model.resources_released
        report['cycles'].append(dict(cycle=index+1,elapsed_seconds=time.monotonic()-started,
            rss_before_kib=before,rss_after_close_kib=rss(),resources_released=model.resources_released,
            wrong_thread_refused=wrong_thread[0],detections=detections,timings=samples))
    report['passed']=True
    Path(a.output).write_text(json.dumps(report,indent=2,allow_nan=False));print(json.dumps(report,allow_nan=False))


if __name__=='__main__':main()
