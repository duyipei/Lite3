"""Match identical real RTSP frames to compare decoder buffering, no exposure clock."""
import cv2,hashlib,json,os,threading,time
from pathlib import Path
os.environ.setdefault('OPENCV_FFMPEG_CAPTURE_OPTIONS','rtsp_transport;tcp|fflags;nobuffer|flags;low_delay')
results={'default':{},'single':{}};metadata={};stop=threading.Event();errors=[]


def capture(name,threads):
    cap=None
    try:
        args=[cv2.CAP_PROP_OPEN_TIMEOUT_MSEC,5000,cv2.CAP_PROP_READ_TIMEOUT_MSEC,2000]
        if threads is not None:args.extend([cv2.CAP_PROP_N_THREADS,threads])
        cap=cv2.VideoCapture('rtsp://192.168.1.120:8554/test',cv2.CAP_FFMPEG,args)
        if not cap.isOpened():raise RuntimeError('RTSP open failed: '+name)
        metadata[name]={'decoder_threads':cap.get(cv2.CAP_PROP_N_THREADS),'source_fps':cap.get(cv2.CAP_PROP_FPS)}
        while not stop.is_set():
            ok,image=cap.read();now=time.monotonic_ns()
            if not ok:raise RuntimeError('RTSP read failed: '+name)
            key=hashlib.sha256(image.data).hexdigest()
            results[name].setdefault(key,now)
    except Exception as e:errors.append(str(e))
    finally:
        if cap is not None:cap.release()


threads=[threading.Thread(target=capture,args=('default',None)),threading.Thread(target=capture,args=('single',1))]
for t in threads:t.start()
time.sleep(18);stop.set()
for t in threads:t.join(timeout=8)
matched=sorted(set(results['default'])&set(results['single']))
import numpy as np
delta=[(results['default'][k]-results['single'][k])/1e6 for k in matched]
report={'scope':'REAL identical decoded frame hashes; default receive minus single-thread receive',
    'metadata':metadata,'unique_frames':{k:len(v) for k,v in results.items()},'matched_frames':len(matched),'errors':errors,
    'extra_default_decoder_delay_ms':{k:float(f(delta)) for k,f in [('mean',np.mean),('median',np.median),('p95',lambda x:np.percentile(x,95)),('min',min),('max',max)]} if delta else None}
print(json.dumps(report,indent=2))
