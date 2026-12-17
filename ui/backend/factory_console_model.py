"""Data validation and SSH framing for the factory navigation desktop console."""
import base64
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shlex
import struct
import time
import uuid
import zlib

PROTOCOL = 1
HEADER = struct.Struct('!4sI')
MAGIC = b'L3C1'
MAX_FRAME = 1024 * 1024
MAX_POINTS = 200
FACTORY_HASHES = {
    'Task.py': '81b5f59e1f9e94d26c09e9067b7f7b618714d7de61bf93d6e323b213bbecee0d',
    'TaskPoint.py': '2ce1212e70bed019ae063b4a3e937b6403de026896e5be0112c6f26f7ca868b2',
    'TaskTransfer.py': 'f67512d4b0aff4caa3183bf6db9c4fe71843a297469508ae04d1d93ec7fd965a',
    'RobotCommander.py': '5910c1e4472b08793ea834943deb91ad8968b6c0bfe51630c49d1a95154b176e',
    'Constants.py': 'edc385b681f9e3c8574401ba0a4693142e1553502475ac2ae01c54e1f25be550',
}
READ_ONLY = {'select_map', 'ping', 'refresh_mapping', 'verify_map'}
COMMANDS = READ_ONLY | {'initialpose', 'goal', 'start_task', 'cancel', 'stop_navigation', 'prepare_navigation','prepare_mapping','start_mapping','stop_mapping',
                        'manual_enable','manual_drive','manual_disable'}
FRESH_COMMANDS = {'initialpose', 'goal', 'start_task', 'prepare_navigation','prepare_mapping','start_mapping','manual_enable'}
CLIENT_PING_INTERVAL = 2.0
CLIENT_LEASE_SECONDS = 10.0


class ClientLease:
    """Opt-in transport liveness; never stops or replays a factory task.

    Older clients remain compatible until they are restarted. New desktops
    explicitly enable the lease in their periodic read-only ping.
    """
    def __init__(self, timeout=CLIENT_LEASE_SECONDS, clock=time.monotonic):
        self.timeout, self.clock, self.last_seen = timeout, clock, None

    def received(self, heartbeat=False):
        if heartbeat or self.last_seen is not None:
            self.last_seen = self.clock()

    def expired(self):
        return self.last_seen is not None and self.clock()-self.last_seen > self.timeout


class InteractionTokens:
    """Check operator-request freshness in one remote monotonic time domain."""
    def __init__(self, clock=time.monotonic):
        self.clock, self.tokens = clock, {}

    def issue(self):
        value = uuid.uuid4().hex
        self.tokens[value] = self.clock()
        while len(self.tokens) > 8:
            self.tokens.pop(next(iter(self.tokens)))
        return value

    def valid(self, value):
        return isinstance(value, str) and value in self.tokens and self.clock()-self.tokens[value] <= 3


def validate_robot(value):
    if not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_-]*@[A-Za-z0-9][A-Za-z0-9_.-]{0,252}', value):
        raise ValueError('SSH 地址应为用户名@IP或主机名，不接受额外命令或参数')
    return value


def validate_name(value):
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,63}', value):
        raise ValueError('原厂地图名称仅允许字母、数字、下划线和短横线')
    return value


def point(value):
    result = {key: float(value[key]) for key in ('x', 'y', 'yaw')}
    if not all(math.isfinite(v) and abs(v) < 1e6 for v in result.values()):
        raise ValueError('点位必须是有限、有效的地图坐标')
    result['yaw'] = math.atan2(math.sin(result['yaw']), math.cos(result['yaw']))
    return result


def points(values):
    if not isinstance(values, list) or not 1 <= len(values) <= MAX_POINTS:
        raise ValueError('巡航需要 1～%d 个点' % MAX_POINTS)
    return [point(v) for v in values]


def pixel_to_world(x, y, descriptor):
    q = descriptor['orientation']
    yaw = math.atan2(2*(q[3]*q[2]+q[0]*q[1]), 1-2*(q[1]**2+q[2]**2))
    u, v = x*descriptor['resolution'], (descriptor['height']-y)*descriptor['resolution']
    origin = descriptor['position']
    return (origin[0]+math.cos(yaw)*u-math.sin(yaw)*v,
            origin[1]+math.sin(yaw)*u+math.cos(yaw)*v)


def world_to_pixel(x, y, descriptor):
    q = descriptor['orientation']
    yaw = math.atan2(2*(q[3]*q[2]+q[0]*q[1]), 1-2*(q[1]**2+q[2]**2))
    x, y = x-descriptor['position'][0], y-descriptor['position'][1]
    return ((math.cos(yaw)*x+math.sin(yaw)*y)/descriptor['resolution'],
            descriptor['height']-(-math.sin(yaw)*x+math.cos(yaw)*y)/descriptor['resolution'])


def validate_map_point(value, local_map):
    value = point(value)
    d = local_map['descriptor']
    x, top_y = world_to_pixel(value['x'], value['y'], d)
    u, v = math.floor(x), math.floor(d['height']-top_y)
    if not (0 <= u < d['width'] and 0 <= v < d['height']):
        raise ValueError('点位超出所选地图')
    cell = local_map['data'][v*d['width']+u]
    if cell != 0:
        raise ValueError('点位位于静态地图的%s区域，请重新选择' % ('未知' if cell < 0 else '障碍'))
    return value


def factory_records(values):
    return [{'order': i+1, 'robot_pose': {
        'pos_x': p['x'], 'pos_y': p['y'], 'pos_z': 0.0,
        'ori_x': 0.0, 'ori_y': 0.0, 'ori_z': math.sin(p['yaw']/2), 'ori_w': math.cos(p['yaw']/2)},
        'option': {'even_low_speed': True, 'even_medium_speed': False, 'uneven_high_step': False}}
        for i, p in enumerate(points(values))]


def records_to_points(records):
    ordered = sorted(records, key=lambda r: int(r['order']))
    if len({int(r['order']) for r in ordered}) != len(ordered):
        raise ValueError('原厂点位编号重复')
    output = []
    for record in ordered:
        if record.get('option') != {'even_low_speed': True, 'even_medium_speed': False, 'uneven_high_step': False}:
            raise ValueError('此界面使用原厂默认平地低速点位；其他步态不能被静默替换')
        p = record['robot_pose']
        q = [float(p['ori_'+a]) for a in 'xyzw']
        norm = math.sqrt(sum(v*v for v in q))
        if not math.isfinite(norm) or abs(norm-1) > .01:
            raise ValueError('原厂点位四元数不合法')
        output.append({'x': p['pos_x'], 'y': p['pos_y'],
                       'yaw': math.atan2(2*(q[3]*q[2]+q[0]*q[1]), 1-2*(q[1]**2+q[2]**2))})
    return points(output)


def route_document(map_name, descriptor, values):
    return {'version': 1, 'map_name': validate_name(map_name), 'map': descriptor,
            'points': points(values), 'execution': 'factory_Task.py_nearest_then_cyclic'}


def stage_factory_task(factory, job, values, approved=None):
    """Copy the audited factory Task unchanged, with a private ../data folder."""
    approved = FACTORY_HASHES if approved is None else approved
    source = Path(factory)/'pipeline/src/pipeline'
    contents = {name: (source/name).read_bytes() for name in FACTORY_HASHES}
    for name, data in contents.items():
        if hashlib.sha256(data).hexdigest() != approved.get(name):
            raise ValueError('原厂巡航源码版本需重新审查：'+name)
    records = factory_records(values)
    folder, data_folder = Path(job)/'pipeline', Path(job)/'data'
    folder.mkdir(); data_folder.mkdir()
    for name, data in contents.items():
        (folder/name).write_bytes(data)
    for record in records:
        (data_folder/('%03d.json'%record['order'])).write_text(
            json.dumps(record, ensure_ascii=False, indent=2)+'\n')
    (Path(job)/'factory_source_hashes.json').write_text(json.dumps(approved, indent=2)+'\n')
    return folder/'Task.py'


def battery_percent(message):
    value = float(message.percentage)
    if not message.present or not math.isfinite(value) or not 0 <= value <= 1:
        return None
    return round(value*100, 1)


def encode_frame(value):
    body = json.dumps(value, ensure_ascii=False, allow_nan=False, separators=(',', ':')).encode()
    if len(body) > MAX_FRAME:
        raise ValueError('控制台消息超过 1 MiB 限额')
    return HEADER.pack(MAGIC, len(body)) + body


class Decoder:
    def __init__(self):
        self.data = bytearray()

    def feed(self, data):
        if len(self.data)+len(data) > 2*MAX_FRAME+HEADER.size:
            raise ValueError('接收缓存超过上限')
        self.data.extend(data)
        values = []
        while len(self.data) >= HEADER.size:
            magic, size = HEADER.unpack_from(self.data)
            if magic != MAGIC or size > MAX_FRAME:
                raise ValueError('控制台协议不匹配或消息过大')
            end = HEADER.size+size
            if len(self.data) < end:
                break
            def invalid_constant(value):
                raise ValueError('非有限 JSON 数值：'+value)
            value = json.loads(self.data[HEADER.size:end], parse_constant=invalid_constant)
            if not isinstance(value, dict):
                raise ValueError('控制台消息必须为对象')
            values.append(value)
            del self.data[:end]
        return values


def depth_packet(message):
    import numpy as np
    enc = message.encoding.upper()
    if enc in ('16UC1', 'MONO16'):
        dtype = np.dtype('>u2' if message.is_bigendian else '<u2')
    elif enc == '32FC1':
        dtype = np.dtype('>f4' if message.is_bigendian else '<f4')
    else:
        raise ValueError('不支持的深度编码：'+message.encoding)
    w, h, stride = int(message.width), int(message.height), int(message.step)
    if not (0 < w <= 4096 and 0 < h <= 4096 and stride >= w*dtype.itemsize
            and len(message.data) == stride*h):
        raise ValueError('深度图尺寸或行跨度不合法')
    image = np.ndarray((h, w), dtype=dtype, buffer=message.data, strides=(stride, dtype.itemsize))
    step = max(1, math.ceil(h/240), math.ceil(w/320))
    image = image[::step, ::step]  # Preserve the original field-of-view aspect ratio.
    if enc == '32FC1':
        image = np.where(np.isfinite(image), image, 0).astype(np.float64)
        image = np.clip(image, 0, 65.535)*1000
    raw = image.astype('<u2').tobytes()
    return {'type': 'depth', 'width': int(image.shape[1]), 'height': int(image.shape[0]),
            'data': base64.b64encode(zlib.compress(raw, 1)).decode(), 'encoding': '16UC1_mm',
            'frame': message.header.frame_id,
            'source_stamp': [message.header.stamp.sec, message.header.stamp.nanosec]}


def decode_depth(packet):
    import numpy as np
    w, h = int(packet['width']), int(packet['height'])
    if not 0 < w <= 320 or not 0 < h <= 240:
        raise ValueError('深度显示尺寸超过上限')
    decoder = zlib.decompressobj()
    raw = decoder.decompress(base64.b64decode(packet['data'], validate=True), w*h*2+1)
    if len(raw) != w*h*2 or not decoder.eof or decoder.unused_data:
        raise ValueError('深度数据不完整或解压大小异常')
    return np.frombuffer(raw, dtype='<u2').reshape(h, w)


def bootstrap_command(scripts, robot):
    """Load only project-side adapters into RAM; never overwrite factory files."""
    validate_robot(robot)
    modules = ['mapping_diagnostics','factory_rviz_state', 'factory_named_maps', 'factory_console_model',
               'factory_mapping_orchestrator','factory_isolated_mapping','console_readiness','console_factory_jobs','factory_console_map_service', 'console_cloud', 'console_runtime', 'console_manual','factory_console_agent']
    packed = {name: (Path(scripts)/(name+'.py')).read_text() for name in modules}
    payload = base64.b64encode(zlib.compress(json.dumps(packed).encode())).decode()
    code = ("import base64,json,zlib,types,sys,os;"
            "os.environ['_LITE3_FACTORY_THREAD_ENV']=json.dumps({k:os.environ.get(k) for k in ['OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS','NUMEXPR_NUM_THREADS']});"
            "os.environ.update({k:'1' for k in ['OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS','NUMEXPR_NUM_THREADS']});"
            "sources=json.loads(zlib.decompress(base64.b64decode(%r)));" % payload
            + "\nfor name in ['mapping_diagnostics','factory_rviz_state','factory_named_maps','factory_console_model','factory_mapping_orchestrator','factory_isolated_mapping','console_readiness','console_factory_jobs','factory_console_map_service','console_cloud','console_runtime','console_manual']:\n"
              " m=types.ModuleType(name);m.__file__='/home/ysc/lite3_patrol_project/console_v2/in_memory/'+name+'.py';"
              "m.__source__=sources[name];"
              "sys.modules[name]=m;exec(compile(sources[name],m.__file__,'exec'),m.__dict__)\n"
              "exec(compile(sources['factory_console_agent'],'<factory-console-agent>','exec'),"
              "{'__name__':'__main__','__file__':'/home/ysc/lite3_patrol_project/console_v2/in_memory/factory_console_agent.py'})")
    shell = ('exec 9< <(/usr/bin/env -0); export _LITE3_SSH_FD=9; '
             'unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH ROS_PACKAGE_PATH; '
             'source /opt/ros/foxy/setup.bash >/dev/null || exit 1; '
             'source /home/ysc/lite_cog_ros2/navigation2-foxy/install/setup.bash >/dev/null; '
             'source /home/ysc/lite_cog_ros2/nav/install/setup.bash >/dev/null; '
             'exec env ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp '
             'RCUTILS_LOGGING_USE_STDOUT=0 PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1 /usr/bin/python3 -u -c '+shlex.quote(code))
    return shell
