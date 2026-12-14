"""TensorRT 8.5 / PyCUDA. Construct, infer and close on one owning thread."""
import gc
from pathlib import Path
import threading

import numpy as np


class TensorRTModel:
    def __init__(self, engine_path, warmup=10, cuda_preprocess=False):
        # Importing this module on the development VM does not require CUDA.
        import tensorrt as trt
        import pycuda.driver as cuda
        self.trt, self.cuda = trt, cuda
        self.owner = threading.get_ident()
        self.cuda_context = self.runtime = self.engine = self.context = None
        self.stream = self.begin = self.end = None
        self.buffers = []
        self.bindings = []
        self.input_index = self.output_index = None
        self.closed = False
        self.resources_released = False
        self.pushed = False
        self.cuda_preprocess=False;self.cuda_letterbox=None;self.prepared=False
        self.logger = trt.Logger(trt.Logger.WARNING)
        try:
            cuda.init()
            self.cuda_context = cuda.Device(0).retain_primary_context()
            self.cuda_context.push()
            self.pushed = True
            self.runtime = trt.Runtime(self.logger)
            self.engine = self.runtime.deserialize_cuda_engine(Path(engine_path).read_bytes())
            if self.engine is None:
                raise RuntimeError('TensorRT engine deserialization failed')
            if self.engine.has_implicit_batch_dimension:
                raise ValueError('Expected explicit batch engine')
            self.context = self.engine.create_execution_context()
            if self.context is None:
                raise RuntimeError('Cannot create TensorRT execution context')
            self.metadata = []
            for index in range(self.engine.num_bindings):
                shape = tuple(self.context.get_binding_shape(index))
                dtype = np.dtype(trt.nptype(self.engine.get_binding_dtype(index)))
                if any(d <= 0 for d in shape):
                    raise ValueError('Only the existing static-shape engine is supported')
                host = cuda.pagelocked_empty(int(np.prod(shape)), dtype)
                self.buffers.append(dict(host=host, device=None, shape=shape))
                self.buffers[-1]['device'] = cuda.mem_alloc(host.nbytes)
                host = None
                self.bindings.append(int(self.buffers[-1]['device']))
                is_input = self.engine.binding_is_input(index)
                self.metadata.append(dict(name=self.engine.get_binding_name(index),
                    shape=list(shape), dtype=str(dtype), is_input=is_input))
                if is_input:
                    if self.input_index is not None:
                        raise ValueError('Expected one image input')
                    self.input_index = index
                else:
                    if self.output_index is not None:
                        raise ValueError('Expected one YOLO output')
                    self.output_index = index
            if self.input_index is None or self.output_index is None:
                raise ValueError('Missing input/output binding')
            self.input_shape = self.buffers[self.input_index]['shape']
            if self.input_shape != (1, 3, 640, 640) or self.buffers[self.output_index]['shape'] != (1, 84, 8400):
                raise ValueError('Engine is not the verified YOLO11n 640 COCO engine')
            if any(b['host'].dtype != np.float32 for b in self.buffers):
                raise ValueError('Expected FP32 engine I/O (internal FP16 is permitted)')
            self.stream = cuda.Stream()
            self.begin, self.end = cuda.Event(), cuda.Event()
            sample = np.full(self.input_shape, .5, np.float32)
            for _ in range(warmup):
                self.infer(sample)
            if cuda_preprocess:
                from cuda_preprocess import CudaLetterbox
                self.cuda_letterbox=CudaLetterbox(cuda,Path(engine_path).parent.parent/'results/cuda_preprocess_cache')
                self.cuda_preprocess=True
                for _ in range(2):
                    self.prepare_bgr(np.zeros((640,640,3),np.uint8));self.infer_prepared()
        except BaseException:
            self.close()
            raise

    def _check_thread(self):
        if threading.get_ident() != self.owner:
            raise RuntimeError('CUDA model must be used and released on its owning thread')

    def infer(self, tensor):
        """Output is a reused pinned host view, valid until the next infer/close."""
        self._check_thread()
        if self.closed:
            raise RuntimeError('Model is closed')
        if tensor.shape != self.input_shape or tensor.dtype != np.float32 or not np.isfinite(tensor).all():
            raise ValueError('Invalid FP32 image tensor')
        inp, out = self.buffers[self.input_index], self.buffers[self.output_index]
        np.copyto(inp['host'], tensor.reshape(-1))
        self.cuda.memcpy_htod_async(inp['device'], inp['host'], self.stream)
        self.prepared=False
        return self.infer_prepared()

    def prepare_bgr(self,image):
        self._check_thread()
        if self.closed or not self.cuda_preprocess:raise RuntimeError('CUDA preprocessing is not enabled')
        transform=self.cuda_letterbox.prepare(image,self.buffers[self.input_index]['device'],self.stream)
        self.prepared=True
        return transform

    def infer_prepared(self):
        self._check_thread()
        if self.closed:raise RuntimeError('Model is closed')
        out=self.buffers[self.output_index]
        self.begin.record(self.stream)
        if not self.context.execute_async_v2(bindings=self.bindings, stream_handle=self.stream.handle):
            raise RuntimeError('TensorRT execute_async_v2 failed')
        self.end.record(self.stream)
        self.cuda.memcpy_dtoh_async(out['host'], out['device'], self.stream)
        self.stream.synchronize()
        timing=dict(gpu_ms=float(self.begin.time_till(self.end)))
        if self.prepared:timing['gpu_preprocess_ms']=float(self.cuda_letterbox.begin.time_till(self.cuda_letterbox.end))
        return out['host'].reshape(out['shape']),timing

    def close(self):
        self._check_thread()
        if self.closed:
            return
        self.closed = True
        # Keep the primary context current until every CUDA-owning object dies.
        try:
            if self.stream is not None:
                self.stream.synchronize()
        finally:
            try:
                self.context = None
                if self.cuda_letterbox is not None:self.cuda_letterbox.close();self.cuda_letterbox=None
                for buf in self.buffers:
                    if buf['device'] is not None:
                        buf['device'].free()
                        buf['device'] = None
                    buf['host'] = None
                self.buffers.clear()
                self.bindings.clear()
                self.begin = self.end = self.stream = None
                self.engine = None
                self.runtime = None
                gc.collect()
            finally:
                if self.cuda_context is not None:
                    if self.pushed:
                        self.cuda_context.pop()
                        self.pushed = False
                    self.cuda_context.detach()
                    self.cuda_context = None
        self.resources_released = True

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()
