"""Existing NVDEC capability experiment; same RTSP, resolution and BGR input."""
import argparse,json,time
from pathlib import Path
import numpy as np
import gi
gi.require_version('Gst','1.0');gi.require_version('GstApp','1.0')
from gi.repository import Gst,GstApp


def main():
    p=argparse.ArgumentParser();p.add_argument('--seconds',type=float,default=25);p.add_argument('--output',required=True)
    p.add_argument('--explicit-caps',action='store_true');a=p.parse_args()
    Gst.init(None)
    parser=('h264parse config-interval=-1 disable-passthrough=true ! video/x-h264,stream-format=byte-stream,alignment=au'
        if a.explicit_caps else 'h264parse')
    description=('rtspsrc location=rtsp://192.168.1.120:8554/test protocols=tcp latency=50 drop-on-latency=true tcp-timeout=5000000 '
        '! application/x-rtp,media=video,encoding-name=H264 ! rtph264depay ! '+parser+' ! nvv4l2decoder '
        '! nvvidconv ! video/x-raw,format=BGRx ! videoconvert ! video/x-raw,format=BGR '
        '! appsink name=frames max-buffers=1 drop=true sync=false')
    pipeline=Gst.parse_launch(description);sink=pipeline.get_by_name('frames');bus=pipeline.get_bus()
    samples=[];width=height=0;first_cpu=None;start=time.monotonic_ns();cpu_start=time.process_time_ns();errors=[]
    try:
        pipeline.set_state(Gst.State.PLAYING)
        while (time.monotonic_ns()-start)/1e9<a.seconds:
            sample=sink.emit('try-pull-sample',Gst.SECOND//2)
            if sample is None:
                message=bus.pop_filtered(Gst.MessageType.ERROR)
                if message is not None:raise RuntimeError(str(message.parse_error()))
                continue
            caps=sample.get_caps().get_structure(0);width=caps.get_value('width');height=caps.get_value('height')
            buffer=sample.get_buffer();data=buffer.extract_dup(0,buffer.get_size())
            if len(data)!=width*height*3:raise ValueError('Unexpected BGR stride or padding')
            frame=np.frombuffer(data,np.uint8).reshape(height,width,3)
            samples.append({'receive_monotonic_ns':time.monotonic_ns(),'source_pts_ns':int(buffer.pts),'bytes':len(data)})
            if len(samples)==1:
                import cv2
                cv2.imwrite(str(Path(a.output).with_suffix('.jpg')),frame)
    except Exception as e:errors.append(str(e))
    finally:
        pipeline.set_state(Gst.State.NULL);pipeline.get_state(Gst.SECOND*3)
    elapsed=(time.monotonic_ns()-start)/1e9
    if not samples and not errors:errors.append('No decoded frames received; capability probe FAILED')
    report={'source':'rtsp://192.168.1.120:8554/test','capture':'existing GStreamer + nvv4l2decoder/VIC; no install',
        'explicit_caps':a.explicit_caps,'passed':bool(samples) and not errors,
        'resolution':[width,height],'frames':len(samples),'receive_fps':(len(samples)-1)*1e9/(samples[-1]['receive_monotonic_ns']-samples[0]['receive_monotonic_ns']) if len(samples)>1 else 0,
        'process_cpu_percent_one_core':100*(time.process_time_ns()-cpu_start)/1e9/elapsed,'elapsed_seconds':elapsed,'errors':errors,'samples':samples}
    Path(a.output).write_text(json.dumps(report,indent=2));print(json.dumps({k:v for k,v in report.items() if k!='samples'},indent=2))
    return 0 if report['passed'] else 1


if __name__=='__main__':raise SystemExit(main())
