"""YOLO11 detection math; no torch, ROS or CUDA dependency."""
from dataclasses import dataclass
import time

import cv2
import numpy as np

COCO_NAMES = (
    'person', 'bicycle', 'car', 'motorcycle', 'airplane', 'bus', 'train', 'truck',
    'boat', 'traffic light', 'fire hydrant', 'stop sign', 'parking meter', 'bench',
    'bird', 'cat', 'dog', 'horse', 'sheep', 'cow', 'elephant', 'bear', 'zebra',
    'giraffe', 'backpack', 'umbrella', 'handbag', 'tie', 'suitcase', 'frisbee',
    'skis', 'snowboard', 'sports ball', 'kite', 'baseball bat', 'baseball glove',
    'skateboard', 'surfboard', 'tennis racket', 'bottle', 'wine glass', 'cup',
    'fork', 'knife', 'spoon', 'bowl', 'banana', 'apple', 'sandwich', 'orange',
    'broccoli', 'carrot', 'hot dog', 'pizza', 'donut', 'cake', 'chair', 'couch',
    'potted plant', 'bed', 'dining table', 'toilet', 'tv', 'laptop', 'mouse',
    'remote', 'keyboard', 'cell phone', 'microwave', 'oven', 'toaster', 'sink',
    'refrigerator', 'book', 'clock', 'vase', 'scissors', 'teddy bear',
    'hair drier', 'toothbrush',
)


@dataclass(frozen=True)
class Letterbox:
    width: int
    height: int
    scale: float
    left: int
    top: int


def preprocess(image, size=640, encoding='bgr8'):
    if (not isinstance(image, np.ndarray) or image.dtype != np.uint8 or
            image.ndim != 3 or image.shape[2] != 3 or min(image.shape[:2]) < 1):
        raise ValueError('Expected a nonempty uint8 HWC three-channel image')
    if encoding not in ('bgr8', 'rgb8'):
        raise ValueError('Unsupported encoding: ' + str(encoding))
    h, w = image.shape[:2]
    r = min(size / h, size / w)
    rw, rh = round(w * r), round(h * r)
    dw, dh = (size - rw) / 2, (size - rh) / 2
    left, right = round(dw - .1), round(dw + .1)
    top, bottom = round(dh - .1), round(dh + .1)
    resized = cv2.resize(image, (rw, rh), interpolation=cv2.INTER_LINEAR) if (rw, rh) != (w, h) else image
    padded = cv2.copyMakeBorder(resized, top, bottom, left, right,
                                cv2.BORDER_CONSTANT, value=(114, 114, 114))
    if encoding == 'bgr8':
        padded = padded[:, :, ::-1]
    tensor = np.ascontiguousarray(padded.transpose(2, 0, 1)[None], dtype=np.float32)
    tensor /= 255.
    return tensor, Letterbox(w, h, r, left, top)


class ReusedPreprocessor:
    """Same letterbox math; reuse padding and write RGB planes without transposing."""
    def __init__(self):self.key=None;self.tensor=self.resized=self.transform=None

    def __call__(self,image,size=640):
        if not isinstance(image,np.ndarray) or image.dtype!=np.uint8 or image.ndim!=3 or image.shape[2]!=3 or min(image.shape[:2])<1:
            raise ValueError('Expected a nonempty uint8 BGR image')
        h,w=image.shape[:2];key=(h,w,size)
        if key!=self.key:
            r=min(size/h,size/w);rw,rh=round(w*r),round(h*r)
            left=round((size-rw)/2-.1);top=round((size-rh)/2-.1)
            self.tensor=np.full((1,3,size,size),np.float32(114)/np.float32(255),np.float32)
            self.resized=np.empty((rh,rw,3),np.uint8);self.transform=Letterbox(w,h,r,left,top);self.key=key
        target=self.resized
        if target.shape[:2]==image.shape[:2]:target=image
        else:cv2.resize(image,(target.shape[1],target.shape[0]),dst=target,interpolation=cv2.INTER_LINEAR)
        t=self.transform;rh,rw=target.shape[:2]
        for channel in range(3):
            np.divide(target[:,:,2-channel],np.float32(255),out=self.tensor[0,channel,t.top:t.top+rh,t.left:t.left+rw],dtype=np.float32)
        return self.tensor,self.transform


def box_iou_one(box, boxes):
    wh = np.maximum(0, np.minimum(box[2:], boxes[:, 2:]) - np.maximum(box[:2], boxes[:, :2]))
    inter = wh[:, 0] * wh[:, 1]
    a = np.maximum(0, box[2] - box[0]) * np.maximum(0, box[3] - box[1])
    b = np.maximum(0, boxes[:, 2] - boxes[:, 0]) * np.maximum(0, boxes[:, 3] - boxes[:, 1])
    return inter / np.maximum(a + b - inter, 1e-9)


def postprocess(output, transform, confidence=.25, iou=.45, max_detections=300):
    """(1,84,8400) = decoded xywh + 80 probabilities; no objectness/sigmoid."""
    if not 0 <= confidence <= 1 or not 0 <= iou <= 1 or max_detections < 1:
        raise ValueError('Invalid postprocessing thresholds')
    raw = np.asarray(output)
    if raw.shape != (1, 84, 8400):
        raise ValueError('Unexpected YOLO11n output shape: ' + str(raw.shape))
    if not np.isfinite(raw).all():
        raise ValueError('Nonfinite TensorRT output')
    # The engine is channel-major. Reducing contiguous score channels avoids
    # copying/transposing all 8,400 x 80 scores for an argmax on every frame.
    class_scores = raw[0, 4:]
    scores = class_scores.max(axis=0)
    if scores.min() < -.01 or scores.max() > 1.01:
        raise ValueError('Expected class probabilities, not logits')
    selected = np.flatnonzero((scores > confidence) & (raw[0, 2] > 0) & (raw[0, 3] > 0))
    if not len(selected):
        return []
    labels = class_scores[:, selected].argmax(axis=0)
    predictions = raw[0, :4][:, selected].T
    scores = scores[selected]
    boxes = np.empty((len(scores), 4), dtype=np.float32)
    boxes[:, :2] = predictions[:, :2] - predictions[:, 2:4] / 2
    boxes[:, 2:] = predictions[:, :2] + predictions[:, 2:4] / 2
    # Separate classes explicitly: overlapping objects of different classes survive.
    keep = []
    for label in np.unique(labels):
        order = np.flatnonzero(labels == label)
        order = order[np.argsort(-scores[order], kind='stable')]
        while len(order):
            best = order[0]
            keep.append(best)
            order = order[1:]
            if len(order):
                order = order[box_iou_one(boxes[best], boxes[order]) <= iou]
    keep = sorted(keep, key=lambda idx: -float(scores[idx]))[:max_detections]
    boxes[:, [0, 2]] = (boxes[:, [0, 2]] - transform.left) / transform.scale
    boxes[:, [1, 3]] = (boxes[:, [1, 3]] - transform.top) / transform.scale
    boxes[:, [0, 2]] = boxes[:, [0, 2]].clip(0, transform.width)
    boxes[:, [1, 3]] = boxes[:, [1, 3]].clip(0, transform.height)
    return [dict(class_id=int(labels[k]), class_name=COCO_NAMES[int(labels[k])],
                 confidence=float(scores[k]), bbox_xyxy=boxes[k].tolist())
            for k in keep if boxes[k, 2] > boxes[k, 0] and boxes[k, 3] > boxes[k, 1]]


def detect(model, image, confidence=.25, iou=.45, max_detections=300):
    start = time.monotonic_ns()
    if getattr(model,'cuda_preprocess',False):
        transform=model.prepare_bgr(image)
    else:
        if not hasattr(model,'preprocessor'):model.preprocessor=ReusedPreprocessor()
        tensor, transform = model.preprocessor(image, model.input_shape[-1])
    pre_done = time.monotonic_ns()
    output, inference = model.infer_prepared() if getattr(model,'cuda_preprocess',False) else model.infer(tensor)
    infer_done = time.monotonic_ns()
    detections = postprocess(output, transform, confidence, iou, max_detections)
    end = time.monotonic_ns()
    return detections, dict(preprocess_ms=(pre_done-start)/1e6,
        **({'gpu_preprocess_ms':inference['gpu_preprocess_ms']} if 'gpu_preprocess_ms' in inference else {}),
        gpu_ms=inference['gpu_ms'], transfer_inference_ms=(infer_done-pre_done)/1e6,
        postprocess_ms=(end-infer_done)/1e6, detection_ms=(end-start)/1e6)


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
