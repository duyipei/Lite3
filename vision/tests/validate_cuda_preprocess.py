"""Jetson only: require bit-identical CPU/CUDA input and engine output before use."""
import argparse
import json
from pathlib import Path
import sys
import time
import cv2
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from tensorrt_inference import TensorRTModel
from yolo_processing import preprocess


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--engine',required=True)
    parser.add_argument('--image');parser.add_argument('--output',required=True);a=parser.parse_args()
    cv2.setNumThreads(1);rng=np.random.RandomState(45);rows=[]
    images=[rng.randint(0,256,(h,w,3),np.uint8) for h,w in [(720,1280),(427,1280),(640,640),(333,221),(480,640)]]
    if a.image:
        image=cv2.imread(a.image)
        if image is None:raise ValueError('Real-camera validation image missing')
        images.append(image)
    model=TensorRTModel(a.engine,warmup=2,cuda_preprocess=True)
    try:
        for image in images:
            tensor,expected_transform=preprocess(image)
            expected=model.infer(tensor)[0].copy()
            t=time.monotonic_ns();actual_transform=model.prepare_bgr(image)
            actual,timing=model.infer_prepared();elapsed=(time.monotonic_ns()-t)/1e6
            device_tensor=np.empty_like(tensor)
            model.cuda.memcpy_dtoh(device_tensor,model.buffers[model.input_index]['device'])
            tensor_error=float(np.max(np.abs(tensor-device_tensor)));output_error=float(np.max(np.abs(expected-actual)))
            assert expected_transform==actual_transform
            np.testing.assert_array_equal(tensor,device_tensor)
            np.testing.assert_array_equal(expected,actual)
            rows.append(dict(shape=list(image.shape),tensor_max_abs_error=tensor_error,
                engine_output_max_abs_error=output_error,gpu_preprocess_ms=timing['gpu_preprocess_ms'],
                prepare_and_infer_ms=elapsed,passed=True))
    finally:model.close()
    result=dict(passed=True,engine_rebuilt=False,cuda_resources_released=model.resources_released,cases=rows)
    Path(a.output).write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))


if __name__=='__main__':main()
