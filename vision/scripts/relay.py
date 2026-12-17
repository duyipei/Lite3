"""One RTSP/TCP upstream, independent bounded subscribers on loopback."""
import fcntl
import json
import queue
import signal
import socket
import socketserver
import struct
import threading
import time
import uuid
from settings import ROOT,read_config
from stream import HEADER,LIMIT,HELLO,read_exact,gst


class Subscriber(socketserver.BaseRequestHandler):
    def handle(self):
        sock=self.request
        sock.settimeout(2)
        try:hello=read_exact(sock,len(HELLO))
        except OSError:return
        if hello==b'L3PNG':
            sock.sendall(b'L3PONG')
            return
        if hello!=HELLO:return
        camera=self.server.camera
        sock.setsockopt(socket.IPPROTO_TCP,socket.TCP_NODELAY,1)
        sock.setsockopt(socket.SOL_SOCKET,socket.SO_SNDBUF,131072)
        q=queue.Queue(6)
        with self.server.lock:
            if len(self.server.clients)>=8:return
            self.server.clients.add(q)
        try:
            sock.sendall(struct.pack('!QH',time.monotonic_ns(),len(camera))+camera)
            while True:
                item=q.get(timeout=9)
                if item is None:return
                sock.sendall(item)
        except (OSError,queue.Empty):
            pass
        finally:
            with self.server.lock:self.server.clients.discard(q)


class Relay(socketserver.ThreadingTCPServer):
    allow_reuse_address=True
    daemon_threads=True
    def __init__(self,cfg):
        self.camera=cfg['camera_id'].encode()
        self.clients=set()
        self.lock=threading.Lock()
        super().__init__(('127.0.0.1',cfg['relay_port']),Subscriber)

    def distribute(self,packet):
        with self.lock:
            for q in self.clients:
                try:q.put_nowait(packet)
                except queue.Full:
                    # Do not stall AI or resume on arbitrary inter frames.
                    while True:
                        try:q.get_nowait()
                        except queue.Empty:break
                    q.put_nowait(packet)


def pump(server,cfg,stop):
    G=gst()
    pipeline=G.parse_launch('rtspsrc location='+json.dumps(cfg['camera_url'])+
        ' protocols=tcp latency=50 drop-on-latency=true tcp-timeout=5000000 '
        '! application/x-rtp,media=video,encoding-name=H264 ! rtph264depay '
        '! h264parse config-interval=-1 disable-passthrough=true '
        '! video/x-h264,stream-format=byte-stream,alignment=au '
        '! appsink name=au sync=false max-buffers=4 drop=false')
    sink=pipeline.get_by_name('au')
    uid=uuid.uuid4().bytes
    seq=0
    try:
        pipeline.set_state(G.State.PLAYING)
        last=time.monotonic()
        while not stop.is_set():
            with server.lock:
                if not server.clients:return
            s=sink.emit('try-pull-sample',G.SECOND//5)
            if not s:
                msg=pipeline.get_bus().pop_filtered(G.MessageType.ERROR|G.MessageType.EOS)
                if msg or time.monotonic()-last>5:raise RuntimeError('RTSP interrupted')
                continue
            last=time.monotonic()
            b=s.get_buffer()
            seq+=1
            size=b.get_size()
            if not 0<size<=LIMIT:raise ValueError('invalid H264 unit size')
            key=not b.has_flags(G.BufferFlags.DELTA_UNIT)
            server.distribute(HEADER.pack(uid,seq,time.monotonic_ns(),b.pts,key,size)+b.extract_dup(0,size))
    finally:
        pipeline.set_state(G.State.NULL)
        server.distribute(None)


def main():
    lock=open(ROOT/'results/relay.lock','a')
    fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    cfg=read_config()
    stop=threading.Event()
    for sig in (signal.SIGINT,signal.SIGTERM):signal.signal(sig,lambda *_:stop.set())
    with Relay(cfg) as server:
        threading.Thread(target=server.serve_forever,daemon=True).start()
        idle=time.monotonic()
        while not stop.is_set():
            if not server.clients:
                if time.monotonic()-idle>90:break
                stop.wait(.2)
                continue
            try:pump(server,cfg,stop)
            except Exception as exc:
                print(type(exc).__name__,str(exc),flush=True)
                stop.wait(1)
            idle=time.monotonic()
        server.shutdown()


if __name__=='__main__':main()
