"""Local, read-only PCD preview and CPU depth buffer. No ROS or OpenGL dependency."""
from pathlib import Path
import math
import numpy as np
from PyQt5.QtGui import QImage
from .backend.factory_named_maps import validate_pcd
from .backend.factory_rviz_state import companion

MAX_DISPLAY = 1500000


def read_cloud(path):
    path = Path(path)
    count = validate_pcd(path, strict=True)
    fields = {}
    with path.open('rb') as stream:
        for _ in range(50):
            words = stream.readline(4096).decode('ascii').split()
            if words:
                fields[words[0]] = words[1:]
                if words[0] == 'DATA':
                    break
        offset = stream.tell()
    lengths = [int(s)*int(n) for s,n in zip(fields['SIZE'],fields.get('COUNT',['1']*len(fields['SIZE'])))]
    starts = np.cumsum([0]+lengths[:-1])
    dtype = np.dtype(dict(names=list('xyz'),formats=['<f4']*3,
                          offsets=[int(starts[fields['FIELDS'].index(k)]) for k in 'xyz'],
                          itemsize=sum(lengths)))
    records = np.memmap(path,mode='r',offset=offset,dtype=dtype,shape=(count,))
    # Sample across the entire scan, including the last frame on large maps.
    if count > MAX_DISPLAY:
        records = records[np.linspace(0,count-1,MAX_DISPLAY,dtype=np.int64)]
    xyz = np.column_stack([records[k] for k in 'xyz'])
    xyz = xyz[np.isfinite(xyz).all(axis=1)]
    if not len(xyz):
        raise ValueError('PCD 没有有效 XYZ 点')
    return xyz, count


def basis(yaw, tilt):
    """Rows are screen right, screen up, and toward camera."""
    c,s = math.cos(yaw),math.sin(yaw)
    h,v = math.cos(tilt),math.sin(tilt)
    return np.array([[c,-s,0],[s*h,c*h,v],[-s*v,-c*v,h]])


def bounds(xyz):
    subset = xyz[::max(1,len(xyz)//50000)]
    return np.percentile(subset,[.3,99.7],axis=0)


def palette():
    stops = [[48,100,185],[40,180,236],[53,224,208],[176,235,143],[255,184,83]]
    rgb = np.stack([np.interp(np.linspace(0,4,256),range(5),channel)
                    for channel in zip(*stops)],axis=1)
    return rgb.astype(np.uint8)


COLORS = palette()


def render(xyz, origin, matrix, scale, width, height, limits, ceiling=None, coarse=False):
    """Orthographic splats with per-pixel nearest depth, height colour and depth shading."""
    points = xyz[::max(1,math.ceil(len(xyz)/90000))] if coarse else xyz
    if ceiling is not None:
        points = points[points[:,2] <= ceiling]
    if not len(points) or width<=0 or height<=0:
        return QImage()
    # Explicit arithmetic avoids BLAS worker startup during mouse drags.
    x,y,z = (points - np.asarray(origin,dtype=np.float32)).T
    r,u,n = matrix
    i = np.floor(width*.5 + scale*(r[0]*x + r[1]*y)).astype(np.int32)
    j = np.floor(height*.5 - scale*(u[0]*x + u[1]*y + u[2]*z)).astype(np.int32)
    inside = (i>=0)&(i<width)&(j>=0)&(j<height)
    idx = j[inside]*width+i[inside]
    near = (n[0]*x+n[1]*y+n[2]*z)[inside]
    span = max(.01,float(np.linalg.norm(limits[1]-limits[0])))
    depth = np.clip((near/span+.5)*65534,0,65534).astype(np.uint32)+1
    base,top = limits[:,2]
    colour = np.clip((points[inside,2]-base)*255/max(.01,top-base),0,255).astype(np.uint32)
    buf = np.zeros(width*height,dtype=np.uint32)
    np.maximum.at(buf,idx,(depth<<8)|colour)
    buf = buf.reshape(height,width)
    # Avoid filling interior gaps in dense finished scans.
    if len(idx) < width*height*.8:
        np.maximum(buf[:,1:],buf[:,:-1],out=buf[:,1:])
        np.maximum(buf[1:],buf[:-1],out=buf[1:])
    visible = buf!=0
    values = buf[visible]
    image = np.zeros((height,width,4),np.uint8)
    brightness = .50+.5*(values>>8).astype(np.float32)/65535
    image[visible,:3] = COLORS[values&255]*brightness[:,None]
    image[visible,3] = 255
    return QImage(image.data,width,height,width*4,QImage.Format_RGBA8888).copy()
