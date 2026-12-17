#!/usr/bin/env python3
"""Jetson-only single image validation using the existing TensorRT engine."""
import argparse
import json
from pathlib import Path
import time

import cv2
import numpy as np

from settings import read_config
from tensorrt_inference import TensorRTModel
from yolo_processing import detect, preprocess


def annotate(image, detections, fps, timings, preview_width=None):
    # Draw at the transmitted resolution instead of drawing a full 720p frame
    # and resizing all of it afterwards. Detection coordinates stay original.
    height, width = image.shape[:2]
    if preview_width is not None and width > preview_width:
        canvas = cv2.resize(image, (int(preview_width), round(height*preview_width/width)))
    else:
        canvas = image.copy()
    sx, sy = canvas.shape[1]/width, canvas.shape[0]/height
    font_scale = .48 if canvas.shape[1] <= 640 else .6
    for d in detections:
        x1, y1, x2, y2 = [int(round(v*s)) for v,s in zip(d['bbox_xyxy'],(sx,sy,sx,sy))]
        label = '%s %.2f' % (d['class_name'], d['confidence'])
        color = (50 + d['class_id'] * 29 % 200, 220, 50 + d['class_id'] * 53 % 200)
        cv2.rectangle(canvas, (x1, y1), (x2, y2), color, 2)
        cv2.putText(canvas, label, (x1, max(18, y1-6)), cv2.FONT_HERSHEY_SIMPLEX, font_scale, color, 1, cv2.LINE_AA)
    cv2.rectangle(canvas, (0, 0), (min(canvas.shape[1], 830), 34), (0, 0, 0), -1)
    text = 'YOLO11n | %.1f FPS | GPU %.1f ms | Detect %.1f ms' % (fps, timings['gpu_ms'], timings['detection_ms'])
    cv2.putText(canvas, text, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, font_scale, (255, 255, 255), 1, cv2.LINE_AA)
    return canvas


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('image')
    parser.add_argument('--config')
    parser.add_argument('--output', required=True, help='Directory for JPEG and JSON')
    parser.add_argument('--iterations', type=int, default=20)
    parser.add_argument('--save-output', action='store_true', help='Save raw output for offline parity checks')
    args = parser.parse_args()
    if not 1 <= args.iterations <= 1000:
        parser.error('--iterations must be 1..1000')
    cv2.setNumThreads(1)
    cfg = read_config(args.config)
    image = cv2.imread(args.image)
    if image is None:
        raise ValueError('Cannot decode ' + args.image)
    directory = Path(args.output)
    directory.mkdir(parents=True, exist_ok=True)
    start = time.perf_counter()
    with TensorRTModel(cfg['engine'], int(cfg['warmup_iterations'])) as model:
        initialized = time.perf_counter()
        samples = []
        for _ in range(args.iterations):
            detections, timing = detect(model, image, cfg['confidence_threshold'], cfg['nms_iou_threshold'], int(cfg['max_detections']))
            samples.append(timing)
        if args.save_output:
            tensor, _ = preprocess(image)
            raw, _ = model.infer(tensor)
            np.save(str(directory/'output.npy'), raw)
        result = dict(image=str(Path(args.image).resolve()), width=image.shape[1], height=image.shape[0],
            timestamp_ns=time.time_ns(), timestamp_kind='test_run_wall_time',
            engine=cfg['engine'], engine_bindings=model.metadata,
            initialization_warmup_seconds=initialized-start,
            iterations=args.iterations, detections=detections, timing_samples=samples,
            timing_mean_ms={k: float(np.mean([s[k] for s in samples])) for k in timing},
            detection_p95_ms=float(np.percentile([s['detection_ms'] for s in samples],95)))
        if not cv2.imwrite(str(directory/'annotated.jpg'), annotate(image,detections,0,timing)):
            raise RuntimeError('Could not save result image')
        (directory/'detections.json').write_text(json.dumps(result,indent=2,allow_nan=False))
        print(json.dumps(result,allow_nan=False))
    print('CUDA_RESOURCES_RELEASED', flush=True)


if __name__ == '__main__':
    main()
