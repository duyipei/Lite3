#!/usr/bin/env python3
"""VM only: compare Jetson TensorRT results with the existing official PT weights."""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np
import torch
from ultralytics import YOLO
from ultralytics.data.augment import LetterBox
from ultralytics.models.yolo.detect import DetectionPredictor

from yolo_processing import box_iou_one, preprocess


class FixedSizePredictor(DetectionPredictor):
    # v8.3.40 pre_transform enables minimal rectangular padding for PT even
    # with rect=False. Use its official LetterBox with auto=False explicitly
    # so the CPU reference sees the same fixed 640x640 input as this engine.
    def pre_transform(self, images):
        return [LetterBox(self.imgsz,auto=False,stride=32)(image=x) for x in images]


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--weights',required=True)
    p.add_argument('--image',required=True)
    p.add_argument('--trt-result',required=True)
    p.add_argument('--output',required=True)
    a=p.parse_args()
    torch.set_num_threads(2)
    image=cv2.imread(a.image)
    if image is None:raise ValueError(a.image)
    model=YOLO(a.weights)
    official=model.predict(image,predictor=FixedSizePredictor,imgsz=640,rect=False,conf=.25,iou=.45,max_det=300,
                           classes=None,agnostic_nms=False,device='cpu',verbose=False)[0]
    pt=[dict(class_id=int(c),class_name=official.names[int(c)],confidence=float(s),bbox_xyxy=b.tolist())
        for b,s,c in zip(official.boxes.xyxy.cpu().numpy(),official.boxes.conf.cpu().numpy(),official.boxes.cls.cpu().numpy())]
    trt=json.loads(Path(a.trt_result).read_text())['detections']
    remaining=set(range(len(pt)));matches=[];unmatched_trt=[]
    for d in trt:
        candidates=[i for i in remaining if pt[i]['class_id']==d['class_id']]
        if not candidates:
            unmatched_trt.append(d);continue
        ious=box_iou_one(np.array(d['bbox_xyxy']),np.array([pt[i]['bbox_xyxy'] for i in candidates]))
        k=int(np.argmax(ious));i=candidates[k]
        if ious[k]<.5:
            unmatched_trt.append(d);continue
        remaining.remove(i)
        matches.append(dict(class_name=d['class_name'],iou=float(ious[k]),
            confidence_delta=abs(d['confidence']-pt[i]['confidence']),
            max_box_delta_px=float(np.abs(np.array(d['bbox_xyxy'])-pt[i]['bbox_xyxy']).max())))
    output=Path(a.output);output.mkdir(parents=True,exist_ok=True)
    cv2.imwrite(str(output/'pytorch.jpg'),official.plot())
    result=dict(pytorch=pt,tensorrt=trt,matches=matches,unmatched_pytorch=[pt[i] for i in remaining],
                unmatched_tensorrt=unmatched_trt,settings=dict(imgsz=640,rect=False,letterbox_auto=False,conf=.25,iou=.45,max_det=300,classes='all',device='cpu'),
                passed=not remaining and not unmatched_trt and all(m['iou']>.95 and m['confidence_delta']<.05 for m in matches))
    # Raw output parity additionally isolates preprocessing/NMS differences.
    raw_path=Path(a.trt_result).parent/'output.npy'
    if raw_path.exists():
        tensor,_=preprocess(image)
        with torch.inference_mode():
            raw_pt=model.model(torch.from_numpy(tensor))
            if isinstance(raw_pt,(tuple,list)):raw_pt=raw_pt[0]
            raw_pt=raw_pt.cpu().numpy()
        raw_trt=np.load(str(raw_path))
        result['raw_parity']=dict(shape=list(raw_pt.shape),
            box_mean_abs_delta=float(np.abs(raw_pt[:,:4]-raw_trt[:,:4]).mean()),
            score_mean_abs_delta=float(np.abs(raw_pt[:,4:]-raw_trt[:,4:]).mean()),
            score_max_abs_delta=float(np.abs(raw_pt[:,4:]-raw_trt[:,4:]).max()))
    (output/'comparison.json').write_text(json.dumps(result,indent=2,allow_nan=False))
    print(json.dumps(result,allow_nan=False))
    if not result['passed']:raise SystemExit(1)


if __name__=='__main__':main()
