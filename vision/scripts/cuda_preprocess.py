"""Exact RGB/FP32/padding on the existing CUDA stream; OpenCV resize unchanged."""
from pathlib import Path
import cv2
import numpy as np


class CudaLetterbox:
    def __init__(self, cuda, cache_dir):
        self.cuda=cuda;self.device=self.module=self.kernel=self.host=self.begin=self.end=None
        try:self._initialize(cuda,cache_dir)
        except BaseException:self.close();raise

    def _initialize(self, cuda, cache_dir):
        from pycuda.compiler import SourceModule
        self.cuda=cuda;self.device=None;self.module=self.kernel=None
        self.host=cuda.pagelocked_empty(640*640*3,np.uint8)
        self.begin,self.end=cuda.Event(),cuda.Event()
        cache_dir=Path(cache_dir);cache_dir.mkdir(parents=True,exist_ok=True)
        self.module=SourceModule(r'''
        extern "C" { __device__ __constant__ float normalized[256]; }
        extern "C" __global__ void exact_rgb(const unsigned char* image, float* out,
                int width, int height, int left, int top) {
            int i=blockIdx.x*blockDim.x+threadIdx.x;
            if(i>=3*640*640) return;
            int channel=i/(640*640), p=i%(640*640), x=p%640-left, y=p/640-top;
            unsigned char value=114;
            if(x>=0 && x<width && y>=0 && y<height) value=image[(y*width+x)*3+2-channel];
            out[i]=normalized[value];
        }
        ''',no_extern_c=True,nvcc='/usr/local/cuda/bin/nvcc',cache_dir=str(cache_dir))
        self.kernel=self.module.get_function('exact_rgb')
        # Use the exact CPU FP32 values, including 114 padding. This also
        # avoids differences between compiler division/reciprocal strategies.
        table=np.arange(256,dtype=np.float32);table/=np.float32(255.)
        address,size=self.module.get_global('normalized')
        if size!=table.nbytes:raise RuntimeError('Invalid CUDA normalization table')
        cuda.memcpy_htod(address,table)
        self.device=cuda.mem_alloc(self.host.nbytes);self.key=None;self.resized=None

    def prepare(self,image,target,stream):
        from yolo_processing import Letterbox
        if not isinstance(image,np.ndarray) or image.dtype!=np.uint8 or image.ndim!=3 or image.shape[2]!=3:
            raise ValueError('Expected uint8 BGR image')
        h,w=image.shape[:2]
        if min(h,w)<1:raise ValueError('Empty BGR image')
        scale=min(640/h,640/w);rw,rh=round(w*scale),round(h*scale)
        left=round((640-rw)/2-.1);top=round((640-rh)/2-.1)
        if (rw,rh)!=self.key:self.resized=np.empty((rh,rw,3),np.uint8);self.key=(rw,rh)
        resized=image if (rw,rh)==(w,h) else cv2.resize(image,(rw,rh),dst=self.resized,interpolation=cv2.INTER_LINEAR)
        count=rw*rh*3;np.copyto(self.host[:count].reshape(rh,rw,3),resized)
        self.cuda.memcpy_htod_async(self.device,self.host[:count],stream)
        self.begin.record(stream)
        self.kernel(self.device,target,np.int32(rw),np.int32(rh),np.int32(left),np.int32(top),
                    block=(256,1,1),grid=((3*640*640+255)//256,1),stream=stream)
        self.end.record(stream)
        return Letterbox(w,h,scale,left,top)

    def close(self):
        if self.device is not None:self.device.free();self.device=None
        self.kernel=self.module=None;self.host=None;self.begin=self.end=None
