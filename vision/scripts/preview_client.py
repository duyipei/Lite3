"""Shared latest-JPEG client for the console and standalone viewer; no GUI/ROS/CUDA."""
from collections import deque
import http.client
import math
from pathlib import Path
import re
import socket
import subprocess
import threading
import time
from urllib.parse import urlencode


class SnapshotClient:
    def __init__(self, port, poll_fps=30, max_age=1., slow_seconds=0, stream='annotated'):
        if not .1 <= poll_fps <= 60:raise ValueError('Invalid preview rate')
        if stream not in ('raw','annotated'):raise ValueError('Invalid stream')
        self.path='/raw.jpg' if stream=='raw' else '/frame.jpg'
        self.port,self.interval,self.max_age=port,1/poll_fps,max_age
        self.slow_seconds=slow_seconds
        self.lock=threading.Lock();self.stopping=threading.Event()
        self.latest=None;self.error='等待识别画面'
        self.received=self.errors=self.stale=self.duplicates=0
        self.samples=deque(maxlen=10000)
        self.thread=threading.Thread(target=self._read,name='latest-jpeg-reader',daemon=True)

    def start(self):self.thread.start()

    def _read(self):
        connection=None;sequence=-1;run_id=''
        try:
            while not self.stopping.is_set():
                begin=time.monotonic()
                try:
                    if connection is None:
                        connection=http.client.HTTPConnection('127.0.0.1',self.port,timeout=.8)
                    connection.request('GET',self.path+'?'+urlencode(dict(after=sequence,run_id=run_id,wait_ms=100)))
                    response=connection.getresponse()
                    if response.status==204:
                        response.read();continue
                    if response.status!=200:raise ValueError('HTTP %d'%response.status)
                    length=int(response.getheader('Content-Length','0'))
                    if not 0<length<=1024*1024:raise ValueError('Invalid JPEG length')
                    jpeg=response.read(length)
                    elapsed=time.monotonic()-begin
                    if len(jpeg)!=length:raise ValueError('Truncated JPEG')
                    age=float(response.getheader('X-Frame-Age-Ms'))/1000+elapsed
                    new_sequence=int(response.getheader('X-Frame-Sequence'))
                    new_run=response.getheader('X-Run-Id','raw')
                    if not math.isfinite(age) or not 0<=age<=self.max_age:
                        self.stale+=1;continue
                    if new_run==run_id and new_sequence<=sequence:
                        self.duplicates+=1;continue
                    width=int(response.getheader('X-Preview-Width',response.getheader('X-Image-Width','0')))
                    height=int(response.getheader('X-Preview-Height',response.getheader('X-Image-Height','0')))
                    if not 0<width<=1920 or not 0<height<=1080:raise ValueError('Invalid JPEG dimensions')
                    fps=float(response.getheader('X-Detection-Fps','0'))
                    gpu=float(response.getheader('X-Gpu-Ms','0'));detect=float(response.getheader('X-Detection-Ms','0'))
                    if not all(math.isfinite(v) and v>=0 for v in (fps,gpu,detect)):raise ValueError('Invalid timing headers')
                    packet=dict(jpeg=jpeg,width=width,height=height,sequence=new_sequence,run_id=new_run,
                        received_monotonic=time.monotonic(),age_seconds=age,inference_fps=fps,gpu_ms=gpu,detection_ms=detect)
                    with self.lock:
                        self.latest=packet;self.error='';self.received+=1
                    self.samples.append(dict(sequence=new_sequence,run_id=new_run,age_upper_bound_ms=age*1000,request_ms=elapsed*1000))
                    sequence,run_id=new_sequence,new_run
                    if self.slow_seconds:
                        connection.close();connection=None
                        self.stopping.wait(self.slow_seconds)
                except (OSError,ValueError,TypeError,http.client.HTTPException) as error:
                    self.errors+=1
                    with self.lock:self.error=str(error)
                    if connection is not None:connection.close();connection=None
                finally:
                    self.stopping.wait(max(0,self.interval-(time.monotonic()-begin)))
        finally:
            if connection is not None:connection.close()

    def take_latest(self):
        with self.lock:packet,self.latest=self.latest,None
        if packet is not None and time.monotonic()-packet['received_monotonic']+packet['age_seconds']<=self.max_age:
            return packet
        return None

    def close(self):
        self.stopping.set()
        if self.thread.ident is not None:self.thread.join(timeout=2)


def tunnel(robot,key,remote_port=8765,ssh_options=None,env=None):
    if not re.fullmatch(r'[A-Za-z0-9_.-]+@[A-Za-z0-9_.-]+',robot):raise ValueError('Invalid SSH user@host')
    with socket.socket() as reservation:
        reservation.bind(('127.0.0.1',0));port=reservation.getsockname()[1]
    command=['ssh','-N','-T']+(ssh_options if ssh_options is not None else [
        '-o','BatchMode=yes','-o','ConnectTimeout=5'])+[
        '-o','ServerAliveInterval=3','-o','ServerAliveCountMax=2','-o','ExitOnForwardFailure=yes',
        '-L','127.0.0.1:%d:127.0.0.1:%d'%(port,remote_port)]
    if key:command+=['-i',str(Path(key).expanduser())]
    command.append(robot)
    process=subprocess.Popen(command,stdin=subprocess.DEVNULL,stdout=subprocess.DEVNULL,stderr=subprocess.PIPE,env=env,start_new_session=True)
    deadline=time.monotonic()+8
    try:
        while time.monotonic()<deadline:
            if process.poll() is not None:raise RuntimeError('SSH: '+process.stderr.read().decode(errors='replace')[-1500:])
            try:
                with socket.create_connection(('127.0.0.1',port),timeout=.1):return port,process
            except OSError:time.sleep(.1)
        raise TimeoutError('SSH tunnel startup timeout')
    except BaseException:
        process.terminate();process.wait(timeout=3);process.stderr.close();raise
