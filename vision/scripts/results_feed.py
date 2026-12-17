"""Loopback JSON status and latest-only streaming detections. No image endpoint."""
import json
import threading
import time
from urllib.parse import parse_qs,urlsplit
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer


class Feed(ThreadingHTTPServer):
    daemon_threads=True
    def __init__(self,port):
        super().__init__(('127.0.0.1',port),Handler)
        self.changed=threading.Condition()
        self.result=None
        self.published=0.
        self.status={}
        self.done=False

    def start(self):
        threading.Thread(target=self.serve_forever,daemon=True).start()

    def publish(self,result):
        with self.changed:
            self.result=result
            self.published=time.monotonic()
            self.changed.notify_all()

    def close(self):
        with self.changed:
            self.done=True
            self.changed.notify_all()
        self.shutdown()
        self.server_close()


class Handler(BaseHTTPRequestHandler):
    def log_message(self,*args):pass
    def do_GET(self):
        self.connection.settimeout(2)
        s=self.server
        try:
            path=urlsplit(self.path)
            if path.path=='/events':
                self.send_response(200)
                self.send_header('Content-Type','application/x-ndjson')
                self.end_headers()
                previous=None
                while True:
                    with s.changed:
                        s.changed.wait_for(lambda:s.done or s.result is not previous,1)
                        if s.done:return
                        current=s.result
                    data=current if current is not previous and time.monotonic()-s.published<.3 else {}
                    self.wfile.write(json.dumps(data,allow_nan=False).encode()+b'\n')
                    previous=current
            else:
                if path.path=='/detections':
                    args=parse_qs(path.query)
                    try:
                        after=int(args.get('after',[-1])[0])
                        wait=int(args.get('wait_ms',[0])[0])
                        if not 0<=wait<=100:raise ValueError
                    except ValueError:return self.send_error(400)
                    def fresh():
                        r=s.result
                        return (r and time.monotonic()-s.published<.3 and
                                (r['sequence']>after or args.get('run_id',[r['run_id']])[0]!=r['run_id']))
                    with s.changed:
                        if not s.changed.wait_for(fresh,wait/1000):
                            self.send_response(204)
                            self.end_headers()
                            return
                        value=s.result
                elif path.path=='/status':value=s.status
                elif path.path=='/clock':
                    value=dict(wall_ns=time.time_ns(),ntp_synchronized=s.status.get('ntp_synchronized',False))
                else:return self.send_error(404)
                body=json.dumps(value,allow_nan=False).encode()
                self.send_response(200)
                self.send_header('Content-Type','application/json')
                self.send_header('Content-Length',str(len(body)))
                self.end_headers()
                self.wfile.write(body)
        except OSError:pass
