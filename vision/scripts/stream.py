"""Wire format for a single shared RTSP feed. No Qt, CUDA or ROS imports."""
import struct
import time

HEADER = struct.Struct('!16sQQQBI')  # UUID, sequence, relay monotonic ns, RTSP PTS, IDR, length
LIMIT = 4 * 1024 * 1024
HELLO = b'L3AU1'


def read_exact(sock, size):
    data = bytearray()
    while len(data) < size:
        chunk = sock.recv(size-len(data))
        if not chunk:
            raise ConnectionError('stream ended')
        data.extend(chunk)
    return bytes(data)


def units(sock):
    begin = time.monotonic_ns()
    sock.sendall(HELLO)
    remote, size = struct.unpack('!QH', read_exact(sock, 10))
    # Same-host monotonic for AI; midpoint estimate for VM. Reject excess backlog.
    offset = (time.monotonic_ns()+begin)//2 - remote
    camera = read_exact(sock, size).decode()
    stream = None
    last = 0
    synced = False
    waiting=time.monotonic()
    while True:
        uid, seq, stamp, pts, key, size = HEADER.unpack(read_exact(sock, HEADER.size))
        if not 0 < size <= LIMIT or seq <= last or stream not in (None,uid):
            raise ValueError('invalid video stream')
        payload = read_exact(sock,size)
        age = time.monotonic_ns() - stamp - offset
        if age < -400_000_000 or age > 400_000_000:
            raise TimeoutError('relay clock or stream backlog')
        if seq != last+1:
            synced = False
        last,stream = seq,uid
        if not (key or synced):
            if time.monotonic()-waiting>6:raise TimeoutError('waiting for H264 keyframe')
            continue
        waiting=time.monotonic()
        synced = True
        yield dict(camera_id=camera,stream_id=uid.hex(),sequence=seq,
                   source_ns=stamp,source_pts_ns=pts,age_seconds=max(0,age/1e9),
                   received_monotonic=time.monotonic()),payload


def gst():
    import gi
    gi.require_version('Gst','1.0')
    gi.require_version('GstApp','1.0')
    from gi.repository import Gst, GstApp
    Gst.init(None)
    return Gst


class Decoder:
    """Seed PTS with the relay's tag. Never match by decoder-local frame counts."""
    def __init__(self, hardware):
        G=self.G=gst()
        decode=('nvv4l2decoder ! nvvidconv ! video/x-raw,format=BGRx' if hardware
                else 'avdec_h264 max-threads=2')
        required=('nvv4l2decoder','nvvidconv') if hardware else ('avdec_h264',)
        for plugin in required:
            if not G.ElementFactory.find(plugin):raise RuntimeError('缺少 GStreamer 插件 '+plugin)
        self.pipe=G.parse_launch(
            'appsrc name=feed format=time is-live=true block=false '
            'caps=video/x-h264,stream-format=byte-stream,alignment=au ! '
            +decode+' ! videoconvert ! video/x-raw,format=BGR ! '
            'appsink name=out max-buffers=1 drop=true sync=false')
        self.src=self.pipe.get_by_name('feed')
        self.out=self.pipe.get_by_name('out')
        self.pending={}
        if self.pipe.set_state(G.State.PLAYING)==G.StateChangeReturn.FAILURE:
            self.close()
            raise RuntimeError('H264 decoder startup failed')

    def push(self,meta,payload):
        G=self.G
        if self.src.get_property('current-level-bytes')>LIMIT:
            raise RuntimeError('decoder backpressure')
        buf=G.Buffer.new_allocate(None,len(payload),None)
        buf.fill(0,payload)
        # A unique tag survives frame reordering. Unknown tags are never guessed.
        self.base=getattr(self,'base',meta['source_ns'])
        # Align decoder-only tags to microseconds for V4L2 timeval round trips.
        # The original relay timestamp remains untouched in the metadata.
        tag=max(getattr(self,'last_tag',-1000)+1000,
                ((meta['source_ns']-self.base)//1000)*1000)
        self.last_tag=tag
        buf.pts=tag
        self.pending[tag]=meta
        if len(self.pending)>64:self.pending.pop(next(iter(self.pending)))
        if self.src.emit('push-buffer',buf)!=G.FlowReturn.OK:
            raise RuntimeError('H264 decoder rejected input')
        sample=self.out.emit('try-pull-sample',2_000_000)
        if sample is None:
            err=self.pipe.get_bus().pop_filtered(G.MessageType.ERROR)
            if err:raise RuntimeError(str(err.parse_error()[0]))
            return None
        b=sample.get_buffer()
        info=self.pending.pop(b.pts,None)
        caps=sample.get_caps().get_structure(0)
        w,h=caps.get_value('width'),caps.get_value('height')
        stride=(w*3+3)&~3
        if not 0<w<=4096 or not 0<h<=2160 or b.get_size()!=stride*h:
            raise ValueError('invalid decoded frame layout')
        return info,w,h,stride,b.extract_dup(0,b.get_size())

    def close(self):
        self.pipe.set_state(self.G.State.NULL)
