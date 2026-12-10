"""仅为显示抽样原厂 PointCloud2；保留 XYZ，不生成定位或控制输出。"""
import base64
import zlib
import numpy as np

MAX_POINTS=8000

def sample_xyz(message,limit=MAX_POINTS):
    fields={f.name:f for f in message.fields}
    if not {'x','y','z'}.issubset(fields) or message.width*message.height<=0:
        raise ValueError('点云缺少 XYZ')
    endian='>' if message.is_bigendian else '<'
    formats=[];offsets=[]
    for k in ['x','y','z']:
        f=fields[k]
        if f.datatype not in [7,8] or f.count!=1:raise ValueError('XYZ 必须为浮点标量')
        size=4 if f.datatype==7 else 8
        if f.offset<0 or f.offset+size>message.point_step:raise ValueError('点云字段越界')
        formats.append(endian+('f4' if size==4 else 'f8'));offsets.append(f.offset)
    if message.row_step<message.width*message.point_step or len(message.data)<message.row_step*message.height:
        raise ValueError('点云数据截断')
    dtype=np.dtype({'names':['x','y','z'],'formats':formats,'offsets':offsets,'itemsize':message.point_step})
    cloud=np.ndarray((message.height,message.width),dtype=dtype,buffer=message.data,
                     strides=(message.row_step,message.point_step))
    indices=np.linspace(0,message.width*message.height-1,min(limit,message.width*message.height),dtype=np.int64)
    rows,cols=indices//message.width,indices%message.width
    xyz=np.column_stack([cloud[k][rows,cols] for k in ['x','y','z']]).astype('<f4')
    return xyz[np.isfinite(xyz).all(axis=1)&(np.abs(xyz)<10000).all(axis=1)]

def transform_xyz(xyz,transform):
    q=transform.rotation;p=transform.translation
    x,y,z,w=q.x,q.y,q.z,q.w
    if abs(x*x+y*y+z*z+w*w-1)>.02:raise ValueError('TF 四元数无效')
    rotation=np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
        [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
        [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
    return (xyz@rotation.T+np.array([p.x,p.y,p.z])).astype('<f4')

def encode_cloud(xyz):
    return base64.b64encode(zlib.compress(np.asarray(xyz,dtype='<f4').tobytes(),1)).decode('ascii')

def decode_cloud(packet):
    count=packet['count']
    if not isinstance(count,int) or not 0<=count<=MAX_POINTS:raise ValueError('点云数量超限')
    dec=zlib.decompressobj();data=dec.decompress(base64.b64decode(packet['xyz'],validate=True),count*12+1)
    if len(data)!=count*12 or not dec.eof or dec.unused_data:raise ValueError('点云帧大小无效')
    points=np.frombuffer(data,dtype='<f4').reshape(count,3).copy()
    if not np.isfinite(points).all():raise ValueError('点云含非有限坐标')
    return points
