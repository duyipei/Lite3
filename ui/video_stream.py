"""Separate, bounded H264 decode and NDJSON readers. No ROS on the VM."""
from collections import Counter, deque
import http.client
import json
import math
import socket
import threading
import time
from PyQt5.QtGui import QImage
from vision.scripts.stream import Decoder, units


# Media time, independent of the existing transport and playout delays.
HOLD_NS = 150_000_000
RESULT_LIMIT = 16


def identity(m):
    return (m['camera_id'], m['stream_id'], m['width'], m['height'])


def key(m):
    return tuple(m[k] for k in ('camera_id','stream_id','sequence','source_ns','width','height'))


def valid_result(m):
    try:
        if not isinstance(m['camera_id'],str) or not isinstance(m['stream_id'],str):return False
        if not all(type(m[k]) is int and m[k]>=0 for k in
                   ('generated_mono_ns','source_ns','sequence','width','height')):return False
        if not all(math.isfinite(x) for x in (m['fps'],m['timings']['gpu_ms'])):return False
        if not isinstance(m['detections'],list) or len(m['detections'])>300:return False
        for d in m['detections']:
            if not isinstance(d['class_name'],str) or not 0<=d['confidence']<=1:return False
            x,y,r,b=d['bbox_xyxy']
            if not (0<=x<r<=m['width'] and 0<=y<b<=m['height']):return False
        return True
    except (KeyError,ValueError,TypeError,OverflowError):return False


def matched(frame,result,now):
    if not result or identity(frame) != identity(result):
        return False
    if result['source_ns'] is None or result['sequence'] is None:
        return False
    delta = frame['source_ns'] - result['source_ns']
    steps = frame['sequence'] - result['sequence']
    # Both tags come from the same relay, not decoder-local PTS.
    if not (0 <= delta <= HOLD_NS and steps >= 0 and (delta == 0) == (steps == 0)):
        return False
    delay = result['generated_mono_ns'] - result['source_ns']
    age = frame['age_seconds'] + now - frame['received_monotonic']
    return (0 <= delay <= 300_000_000 and 0 <= age <= .3
            and 0 <= now - result['arrived'] <= .3)



class LatestDecodedClient:
    # Fixed playout offset absorbs decode + detection latency. No per-frame AI wait or retry.
    # Measured Jetson detection latency is ~130-260 ms (decode/infer/publish);
    # 200 ms lets results arrive before their frame is played without exceeding the 300 ms expiry.
    PLAYOUT_OFFSET=0.20
    def __init__(self,port,results_port=None):
        self.port=port
        self.results_port=results_port
        self.lock=threading.Lock()
        self.stop=threading.Event()
        self.frames=deque(maxlen=10)
        self.results={}
        self.active_video = None
        self.video_reconnecting = False
        self.source_floor = -1
        self.last_selected = None
        self.last_run = None
        self.retired_runs = deque(maxlen=8)
        self.result_times = deque(maxlen=64)
        self.receipts = deque(maxlen=512)
        self.rx_times = deque(maxlen=128)
        self.reasons = Counter()
        self.receipt_id = 0
        self.last_inference_fps = 0.
        self.last_result_stream = None
        self.last_result_source = None
        self.last_video_source = None
        self.delta_bins = Counter()
        self.counts = dict(new_matches=0, reused=0, unmatched=0, expired=0,
                           out_of_order=0, duplicates=0)
        self.delta_sum = self.delta_max = 0
        self.error_samples=deque(maxlen=5)
        self.received=self.stale=self.duplicates=self.errors=0
        self.dropped_pending=self.dropped_decoded=0
        self.clock_sync={'valid':False,'method':'relay monotonic midpoint estimate'}
        self.socket=None
        self.result_socket=None
        self.last_ai=0.
        self.last_event=0.
        self.ai_fps=self.gpu_ms=0.
        self.video_error=''
        self.threads=[]

    def start(self):
        for target in ([self.video,self.events] if self.results_port else [self.video]):
            t=threading.Thread(target=self.loop,args=(target,),daemon=True,name='wide-'+target.__name__)
            self.threads.append(t)
            t.start()

    def loop(self,target):
        while not self.stop.is_set():
            try:target()
            except Exception as exc:
                self.errors+=1
                self.error_samples.append(target.__name__+': '+str(exc)[:160])
                if target==self.video:self.video_error=str(exc)[:100]
            self.stop.wait(1)

    def _reset_results(self):
        # Keep a watermark so reconnect replay cannot refresh an old result.
        for m in self.results.values():
            if self.active_video == identity(m):
                self.source_floor = max(self.source_floor, m['source_ns'])
        self.results.clear()
        self.last_selected = None
        self.last_ai = 0.
        self.result_times.clear()

    def receive_result(self, m):
        now = time.monotonic()
        with self.lock:
            self.last_event = now
            self.receipt_id += 1
            self.rx_times.append(now)
            self.receipts.append(len(m['detections']))
            run = m.get('run_id')
            if run in self.retired_runs:
                self.counts['out_of_order'] += 1
                return
            if self.last_run is not None and self.last_run != run:
                self.retired_runs.append(self.last_run)
                self._reset_results()
            self.last_run = run
            k = key(m)
            if k in self.results:
                self.duplicates += 1
                self.counts['duplicates'] += 1
                return
            if self.active_video == identity(m):
                if m['source_ns'] <= self.source_floor or (
                        self.last_selected and m['source_ns'] <= self.last_selected[0]):
                    self.counts['out_of_order'] += 1
                    return
            if not 0 <= m['generated_mono_ns'] - m['source_ns'] <= 300_000_000:
                self.counts['expired'] += 1
                self.reasons['generation_age'] += 1
                return
            self.last_result_stream = m['stream_id']
            self.last_result_source = m['source_ns']
            self.last_inference_fps = m['fps']
            self.result_times.append(now)
            m['arrived'] = now
            self.results[k] = m
            if len(self.results) > RESULT_LIMIT:
                oldest = min(self.results, key=lambda k: self.results[k]['source_ns'])
                self.reasons['capacity'] += 1
                del self.results[oldest]

    def _select(self, frame, now):
        # Called under the existing client lock. No decode, I/O or waiting here.
        if frame['source_ns'] < 0:
            self.reasons['unknown_tag'] += 1
            self.counts['unmatched'] += 1
            return None
        self.last_video_source = frame['source_ns']
        stream = identity(frame)
        if stream != self.active_video:
            self.active_video = stream
            self.last_selected = None
            self.last_ai = 0.
            self.source_floor = frame['source_ns'] - 1 if self.video_reconnecting else -1
            self.video_reconnecting = False
            self.results = {k:r for k,r in self.results.items()
                            if identity(r) == stream and r['source_ns'] > self.source_floor}
        best = None
        reason = 'no_result'
        for k, r in list(self.results.items()):
            if identity(r) != stream:
                reason = 'other_stream'
                continue
            stamp = r['source_ns']
            if now - r['arrived'] > .3 or frame['source_ns'] - stamp > HOLD_NS:
                reason = 'arrival_age' if now - r['arrived'] > .3 else 'source_window'
                self.reasons['expired_' + reason] += 1
                del self.results[k]
                self.source_floor = max(self.source_floor, stamp)
                self.counts['expired'] += 1
                continue
            if stamp <= self.source_floor or not matched(frame, r, now):
                reason = 'future' if stamp > frame['source_ns'] else 'tag_or_freshness'
                continue
            if best is None or stamp > best['source_ns']:
                best = r
        if best is None:
            if frame['age_seconds'] + now - frame['received_monotonic'] > .3:
                reason = 'video_age'
            self.reasons['miss_' + reason] += 1
            self.counts['unmatched'] += 1
            return None
        tag = (best['source_ns'], best['sequence'])
        if tag == self.last_selected:
            self.counts['reused'] += 1
        else:
            self.counts['new_matches'] += 1
            self.last_selected = tag
            # Empty detections supersede older boxes just like non-empty ones.
            self.source_floor = max(self.source_floor, tag[0] - 1)
            self.results = {k:r for k,r in self.results.items()
                            if r['source_ns'] >= tag[0]}
        delta = frame['source_ns'] - tag[0]
        self.delta_bins[str(delta // 10_000_000 * 10)] += 1
        if not best['detections']:
            self.reasons['matched_empty_frames'] += 1
        self.delta_sum += delta
        self.delta_max = max(self.delta_max, delta)
        frame['detection_delta_ms'] = delta / 1e6
        frame['overlay_until'] = min(now + (HOLD_NS - delta) / 1e9, best['arrived'] + .3)
        self.last_ai = now
        self.ai_fps = best['fps']
        self.gpu_ms = best['timings']['gpu_ms']
        return best

    def overlay_report(self, drain=False):
        with self.lock:
            n = self.counts['new_matches'] + self.counts['reused']
            now = time.monotonic()
            recent = [t for t in self.result_times if now - t <= 2]
            span = recent[-1] - recent[0] if recent else 0
            samples = list(self.receipts)
            recent_rx = [t for t in self.rx_times if now-t <= 2]
            if drain:
                self.receipts.clear()
            return dict(self.counts, received_results=self.receipt_id,
                        targets_per_result=samples, reasons=dict(self.reasons),
                        video_stream=self.active_video[1] if self.active_video else None,
                        result_stream=self.last_result_stream, detector_run=self.last_run,
                        last_video_source_ns=self.last_video_source,
                        last_result_source_ns=self.last_result_source,
                        source_delta_10ms_bins=dict(self.delta_bins),
                        detector_reported_fps=self.last_inference_fps if span else None,
                        received_hz=(len(recent_rx)-1)/(recent_rx[-1]-recent_rx[0])
                        if recent_rx and recent_rx[-1]>recent_rx[0] else 0.,
                        result_hz=(len(recent)-1)/span if span else 0.,
                        mean_delta_ms=self.delta_sum / n / 1e6 if n else None,
                        max_delta_ms=self.delta_max / 1e6 if n else None)

    def events(self):
        conn=http.client.HTTPConnection('127.0.0.1',self.results_port,timeout=3)
        try:
            conn.request('GET','/events')
            self.result_socket=conn.sock
            res=conn.getresponse()
            if res.status!=200:raise ValueError('AI stream unavailable')
            with self.lock:
                self._reset_results()
            while not self.stop.is_set():
                line=res.readline(262144)
                if not line or not line.endswith(b'\n'):raise ConnectionError('AI disconnected')
                m=json.loads(line)
                if not m:continue
                if not valid_result(m):raise ValueError('invalid detection record')
                self.receive_result(m)
        finally:
            with self.lock:
                self.reasons["events_disconnect"] += 1
            self.result_socket=None
            conn.close()
            # A disconnected AI may still have a valid result until its deadline.

    def video(self):
        dec=Decoder(False)
        try:
            with socket.create_connection(('127.0.0.1',self.port),timeout=5) as sock:
                self.socket=sock
                last=time.monotonic()
                for item,payload in units(sock):
                    if self.stop.is_set():break
                    if time.monotonic()-last>6:raise TimeoutError('H264 decode timeout')
                    start=time.monotonic()
                    decoded=dec.push(item,payload)
                    if not decoded:continue
                    m,w,h,stride,pixels=decoded
                    last=time.monotonic()
                    if m is None:
                        # Keep playback even if a decoder fails to preserve PTS.
                        m=dict(item,stream_id='unmatched',source_ns=-1)
                    img=QImage(pixels,w,h,stride,QImage.Format_BGR888).copy() if hasattr(QImage,'Format_BGR888') else QImage(pixels,w,h,stride,QImage.Format_RGB888).rgbSwapped()
                    packet=dict(m,width=w,height=h,decoded_image=img,run_id=m['stream_id'],
                                decode_ms=(last-start)*1000)
                    with self.lock:
                        if len(self.frames)==self.frames.maxlen:self.dropped_decoded+=1
                        self.frames.append(packet)
                        self.received+=1
                        self.video_error=''
        finally:
            self.socket=None
            dec.close()
            with self.lock:
                self.frames.clear()
                self._reset_results()
                self.reasons["video_disconnect"] += 1
                self.active_video = None
                self.video_reconnecting = True

    def take_latest(self):
        now=time.monotonic()
        packet=None
        with self.lock:
            while self.frames and now-self.frames[0]['received_monotonic']>=self.PLAYOUT_OFFSET:
                if packet:self.dropped_decoded+=1
                packet=self.frames.popleft()
            if not packet:return None
            if now-packet['received_monotonic']+packet['age_seconds']>.4:
                self.stale+=1
                return None
            r = self._select(packet, now)
        packet['detections'] = r['detections'] if r is not None else []
        live=now-self.last_ai<1
        packet.update(inference_fps=self.ai_fps if live else 0.,gpu_ms=self.gpu_ms if live else 0.)
        return packet

    def close(self):
        self.stop.set()
        for sock in (self.socket,self.result_socket):
            if sock:
                try:sock.shutdown(socket.SHUT_RDWR)
                except OSError:pass
