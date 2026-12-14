"""Loopback HTTP snapshots, one stored JPEG, bounded clients and socket timeouts."""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import socket
import threading
import time
from collections import deque
from urllib.parse import parse_qs, urlparse


class SnapshotStore:
    def __init__(self, max_age=1.):
        self.lock = threading.Lock()
        self.changed = threading.Condition(self.lock)
        self.result = None
        self.raw_result = None
        self.status = dict(state='initializing')
        self.max_age = max_age
        self.sent_frames=self.send_errors=self.sent_bytes=0;self.send_ms=deque(maxlen=10000)

    def note_send(self,size,elapsed_ms,error=False):
        with self.lock:
            self.send_errors+=int(error)
            if not error:self.sent_frames+=1;self.sent_bytes+=size;self.send_ms.append(elapsed_ms)

    def transport_status(self):
        with self.lock:
            values=tuple(self.send_ms)
            result=dict(sent_frames=self.sent_frames,sent_bytes=self.sent_bytes,send_errors=self.send_errors)
        values=sorted(values)
        result.update(send_ms_mean=sum(values)/len(values) if values else 0.,
            send_ms_p95=values[int((len(values)-1)*.95)] if values else 0.)
        return result

    def update(self, jpeg, result, received_monotonic, raw_jpeg=None):
        if len(jpeg) > 1024*1024 or (raw_jpeg is not None and len(raw_jpeg)>1024*1024):
            raise ValueError('Preview JPEG exceeds 1 MiB')
        with self.lock:
            self.result = (jpeg, result, received_monotonic)
            self.raw_result = (raw_jpeg,result,received_monotonic) if raw_jpeg is not None else None
            self.changed.notify_all()

    def set_status(self, status):
        with self.lock:
            self.status = status

    def invalidate(self):
        with self.lock:
            self.result = None
            self.raw_result = None

    def get(self, raw=False):
        with self.lock:
            sample = self.raw_result if raw else self.result
        if sample is None or time.monotonic()-sample[2] > self.max_age:
            return None
        return sample

    def get_status(self):
        with self.lock:
            return dict(self.status)

    def wait_for_newer(self, sequence, run_id, timeout, raw=False):
        deadline=time.monotonic()+timeout
        with self.changed:
            while True:
                sample=self.raw_result if raw else self.result
                if (sample is not None and time.monotonic()-sample[2]<=self.max_age and
                        (sample[1]['sequence']>sequence or (run_id is not None and run_id!=sample[1].get('run_id','raw')))):
                    return sample
                remaining=deadline-time.monotonic()
                if remaining<=0:return None
                self.changed.wait(remaining)


class BoundedServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True
    request_queue_size = 4

    def __init__(self, address, handler):
        self.slots = threading.BoundedSemaphore(4)
        super().__init__(address, handler)

    def process_request(self, request, client_address):
        if not self.slots.acquire(blocking=False):
            self.shutdown_request(request)
            return
        try:
            super().process_request(request, client_address)
        except BaseException:
            self.slots.release()
            raise

    def process_request_thread(self, request, client_address):
        try:
            super().process_request_thread(request, client_address)
        finally:
            self.slots.release()


class SnapshotServer:
    def __init__(self, store, host='127.0.0.1', port=8765):
        if host != '127.0.0.1':
            raise ValueError('Use an SSH tunnel to the loopback server')

        class Handler(BaseHTTPRequestHandler):
            protocol_version = 'HTTP/1.1'
            def setup(self):
                # An idle keep-alive read is not a frame send. Under Nav2 CPU
                # contention a 300 ms idle timeout caused repeated reconnects.
                self.request.settimeout(2.)
                self.request.setsockopt(socket.IPPROTO_TCP,socket.TCP_NODELAY,1)
                self.request.setsockopt(socket.SOL_SOCKET,socket.SO_SNDBUF,65536)
                super().setup()

            def log_message(self, *args):
                pass

            def do_GET(self):
                try:
                    self.respond()
                except (OSError, TimeoutError):
                    # A closed/slow viewer never interrupts inference or ROS.
                    pass

            def respond(self):
                path = urlparse(self.path)
                if path.path=='/clock':
                    self.send_payload(200,json.dumps({'wall_ns':time.time_ns(),
                        'ntp_synchronized':store.get_status().get('ntp_synchronized',False)}).encode(),'application/json')
                    return
                if path.path == '/status':
                    self.send_payload(200, json.dumps(store.get_status(),allow_nan=False).encode(), 'application/json')
                    return
                if path.path not in ('/frame.jpg', '/raw.jpg', '/detections'):
                    self.send_payload(404,b'','text/plain')
                    return
                try:
                    after = int(parse_qs(path.query).get('after',['-1'])[0])
                    wait_ms = int(parse_qs(path.query).get('wait_ms',['0'])[0])
                    if not 0<=wait_ms<=100:raise ValueError('Invalid wait time')
                except (ValueError,TypeError):
                    self.send_payload(400,b'','text/plain')
                    return
                requested_run = parse_qs(path.query).get('run_id',[None])[0]
                raw=path.path=='/raw.jpg'
                sample = store.wait_for_newer(after,requested_run,wait_ms/1000,raw=raw) if wait_ms else store.get(raw=raw)
                if sample is None or (sample[1]['sequence'] <= after and
                        (requested_run is None or requested_run == sample[1].get('run_id','raw'))):
                    self.send_payload(204,b'','text/plain')
                    return
                jpeg, result, received = sample
                payload, kind = ((jpeg,'image/jpeg') if path.path in ('/frame.jpg','/raw.jpg') else
                                 (json.dumps(result,allow_nan=False).encode(),'application/json'))
                headers = {'X-Frame-Sequence': str(result['sequence']),
                           'X-Run-Id': str(result.get('run_id','raw')),
                           'X-Frame-Age-Ms': '%.3f' % ((time.monotonic()-received)*1000),
                           'X-Detection-Fps': '%.3f' % result.get('fps',0),
                           'X-Image-Width': str(result['width']),
                           'X-Image-Height': str(result['height']),
                           'X-Preview-Width': str(result.get('annotated_width',result['width'])),
                           'X-Preview-Height': str(result.get('annotated_height',result['height'])),
                           'X-Gpu-Ms': '%.3f'%result.get('timings',{}).get('gpu_ms',0),
                           'X-Detection-Ms': '%.3f'%result.get('timings',{}).get('detection_ms',0)}
                headers.update({'X-Capture-Wall-Ns':str(result.get('timestamp_ns',0)),
                    'X-Send-Wall-Ns':str(time.time_ns()),
                    'X-Stage-Timings':json.dumps(result.get('timings',{}),separators=(',',':')),
                    'X-Source-Pts-Ms':str(result.get('source_pts_ms','')),
                    'X-Mode':result.get('mode','http')})
                begin=time.monotonic_ns()
                try:self.send_payload(200,payload,kind,headers)
                except OSError:
                    if kind=='image/jpeg':store.note_send(0,0,True)
                    raise
                if kind=='image/jpeg':store.note_send(len(payload),(time.monotonic_ns()-begin)/1e6)

            def send_payload(self, code, payload, kind, headers=None):
                self.send_response(code)
                self.send_header('Content-Type',kind)
                self.send_header('Content-Length',str(len(payload)))
                self.send_header('Cache-Control','no-store')
                self.send_header('Connection','keep-alive')
                for key,value in (headers or {}).items():
                    self.send_header(key,value)
                self.end_headers()
                if payload:
                    self.request.settimeout(.5)
                    try:self.wfile.write(payload)
                    finally:self.request.settimeout(2.)

        self.server = BoundedServer((host,int(port)),Handler)
        self.thread = threading.Thread(target=self.server.serve_forever,
            kwargs=dict(poll_interval=.1),name='vision-snapshot-server',daemon=True)
        self.thread.start()

    def close(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=2)
