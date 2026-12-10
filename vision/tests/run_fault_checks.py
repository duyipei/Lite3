#!/usr/bin/env python3
"""Jetson integration test: interrupt only a test-owned RTSP TCP relay.

Requires the vision detector to be stopped. Does not interrupt the real camera,
its server, other RTSP readers, factory ROS nodes, interfaces, or networking.
"""
import argparse
import json
from pathlib import Path
import select
import socket
import socketserver
import subprocess
import sys
import threading
import time
from urllib.parse import urlparse
import urllib.request

import yaml

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'))
from settings import read_config


class Relay:
    def __init__(self, remote_host, remote_port, local_port):
        self.sockets=set();self.lock=threading.Lock();self.stopping=threading.Event()
        relay=self
        class Handler(socketserver.BaseRequestHandler):
            def handle(self):
                upstream=None
                try:
                    upstream=socket.create_connection((remote_host,remote_port),timeout=2)
                    pair=(self.request,upstream)
                    for sock in pair:sock.settimeout(.5)
                    with relay.lock:relay.sockets.update(pair)
                    while not relay.stopping.is_set():
                        ready,_,_=select.select(pair,[],[],.2)
                        for source in ready:
                            data=source.recv(65536)
                            if not data:return
                            (upstream if source is self.request else self.request).sendall(data)
                except OSError:pass
                finally:
                    if upstream is not None:upstream.close()
                    with relay.lock:
                        relay.sockets.discard(self.request);relay.sockets.discard(upstream)
        class Server(socketserver.ThreadingTCPServer):
            allow_reuse_address=True
            daemon_threads=True
        self.server=Server(('127.0.0.1',local_port),Handler)
        self.thread=threading.Thread(target=self.server.serve_forever,kwargs={'poll_interval':.1},daemon=True)
        self.thread.start()

    def close(self):
        self.stopping.set()
        with self.lock:
            for sock in list(self.sockets):
                try:sock.shutdown(socket.SHUT_RDWR)
                except OSError:pass
                sock.close()
        self.server.shutdown();self.server.server_close();self.thread.join(timeout=2)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--name',default='fault_'+time.strftime('%Y%m%d_%H%M%S'))
    parser.add_argument('--relay-port',type=int,default=18554)
    args=parser.parse_args()
    config=read_config();source=urlparse(config['camera_url'])
    config['inference_fps']=5
    config['camera_url']='rtsp://127.0.0.1:%d%s'%(args.relay_port,source.path)
    config['camera_read_timeout_ms']=1000
    config['camera_reconnect_seconds']=1
    config_path=ROOT/'results'/(args.name+'_config.yaml')
    config_path.write_text(yaml.safe_dump(config))
    relay=None;started=False;report={'source':source.geturl(),'test_relay':config['camera_url']}
    command=['bash',str(ROOT/'deployment/vision.sh')]
    def status():
        with urllib.request.urlopen('http://127.0.0.1:%d/status'%config['http_port'],timeout=2) as response:
            return json.load(response)
    def wait_for(predicate, timeout=25):
        deadline=time.monotonic()+timeout
        while time.monotonic()<deadline:
            value=status()
            if predicate(value):return value
            time.sleep(.2)
        raise TimeoutError('Expected camera/detector state was not reached')
    try:
        relay=Relay(source.hostname,source.port or 554,args.relay_port)
        subprocess.run(command+['start','--name',args.name,'--config',str(config_path)],check=True,timeout=145)
        started=True
        before=wait_for(lambda s:s['metrics']['processed_frames']>=20)
        report['before_disconnect']=before
        relay.close();relay=None
        disconnected=wait_for(lambda s:not s['camera']['connected'] and s['state']=='camera_disconnected')
        report['disconnected']=disconnected
        count=disconnected['metrics']['processed_frames']
        time.sleep(3)
        held=status()
        with urllib.request.urlopen('http://127.0.0.1:%d/frame.jpg'%config['http_port'],timeout=2) as response:
            code=response.status;response.read()
        report['during_disconnect']=held;report['stale_frame_http_status']=code
        assert held['metrics']['processed_frames']==count,'Old frames were inferred after disconnection'
        assert code==204,'Old JPEG remained available after disconnection'
        with urllib.request.urlopen('http://127.0.0.1:%d/raw.jpg'%config['http_port'],timeout=2) as response:
            raw_code=response.status;response.read()
        report['raw_stale_frame_http_status']=raw_code
        assert raw_code==204,'Old raw JPEG remained available after disconnection'
        assert held['cuda_errors']==0
        relay=Relay(source.hostname,source.port or 554,args.relay_port)
        resumed=wait_for(lambda s:s['camera']['connected'] and s['metrics']['processed_frames']>=count+15)
        report['resumed']=resumed
        assert resumed['camera']['reconnects']>0
        assert resumed['cuda_errors']==0 and resumed['inference_errors']==0
        report['passed']=True
    except BaseException as error:
        report['passed']=False;report['error']=repr(error)
        raise
    finally:
        runtime=ROOT/'results/runtime.json'
        if started and runtime.exists() and Path(json.loads(runtime.read_text())['run_dir']).name==args.name:
            subprocess.run(command+['stop'],check=True,timeout=20)
        if relay:relay.close()
        directory=ROOT/'results'/args.name;directory.mkdir(exist_ok=True)
        if (directory/'summary.json').exists():report['shutdown']=json.loads((directory/'summary.json').read_text())
        (directory/'fault_report.json').write_text(json.dumps(report,indent=2,allow_nan=False))
        print(json.dumps(report,allow_nan=False),flush=True)


if __name__=='__main__':main()
