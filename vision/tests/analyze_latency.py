"""Aggregate measured rows; never equate decode-receive latency with exposure latency."""
import argparse,json
from pathlib import Path
import numpy as np


def stats(values):
    a=np.asarray([v for v in values if v is not None],dtype=float)
    a=a[np.isfinite(a)]
    if not len(a):return None
    return {'count':len(a),'mean':float(a.mean()),'p50':float(np.percentile(a,50)),
        'p95':float(np.percentile(a,95)),'p99':float(np.percentile(a,99)),'max':float(a.max())}


def main():
    p=argparse.ArgumentParser();p.add_argument('root',type=Path);p.add_argument('--viewer',default='accepted_async_viewer')
    a=p.parse_args();viewer=json.loads((a.root/a.viewer/'viewer.json').read_text());rows=viewer['rows']
    latency=[];uncertainty=[];network=[];stages={}
    for r in rows:
        clock=r.get('clock_sync') or {}
        if clock.get('valid') and r.get('capture_wall_ns'):
            latency.append((r['paint_wall_ns']+clock['offset_ns']-r['capture_wall_ns'])/1e6)
            uncertainty.append(clock['uncertainty_ms'])
        if r.get('network_age_ms') is not None:network.append(r['network_age_ms'])
        for k,v in (r.get('timings') or {}).items():
            if isinstance(v,(int,float)):stages.setdefault(k,[]).append(v)
    stream_span=(rows[-1]['paint_monotonic_ns']-rows[0]['paint_monotonic_ns'])/1e9 if len(rows)>1 else 0.
    tail_gap=max(0.,viewer['duration_seconds']-stream_span)
    max_gap=max(viewer['video']['annotated'].get('max_display_gap_seconds') or 0.,tail_gap)
    report={'viewer':a.viewer,'scope':'Jetson decoded-frame receive -> Qt paint event; NOT sensor exposure -> physical display',
        'physical_capture_end_to_end_latency_ms':None,'duration_seconds':viewer['duration_seconds'],
        'stream_span_seconds':stream_span,'terminal_gap_seconds':tail_gap,
        'continuous_duration_meets_600_seconds':stream_span>=600,
        'stability_passed':stream_span>=600 and max_gap<3,
        'maximum_gap_seconds_including_tail':max_gap,
        'painted_frames':len(rows),'viewer_fps':max(0,len(rows)-1)/max(.001,viewer['duration_seconds']),
        'active_stream_paint_fps':viewer['paint_fps'],
        'inference_fps_reported_in_frames':stats([r['inference_fps'] for r in rows]),
        'software_latency_ms':stats(latency),'clock_uncertainty_ms':stats(uncertainty),
        'network_age_ms':stats(network),'stages_ms':{k:stats(v) for k,v in stages.items()},
        'viewer_transport':viewer['video'],'motion_commands_sent':False}
    resource=[]
    for f in (a.root/'jetson').rglob('resources.json'):
        if not any(n in str(f) for n in ('accepted_resources','hardware_resources','reconnected_resources')):continue
        resource.extend(json.loads(f.read_text()))
    source_times=[r['capture_wall_ns'] for r in rows if r.get('capture_wall_ns')]
    if source_times:
        low,high=min(source_times),max(source_times)
        resource=sorted([r for r in resource if low<=r['wall_ns']<=high],key=lambda r:r['wall_ns'])
    report['resource_samples']=len(resource)
    if resource:
        first,last=resource[0].get('vision_status',{}),resource[-1].get('vision_status',{})
        span=(resource[-1]['monotonic_ns']-resource[0]['monotonic_ns'])/1e9
        report['resources']={'cpu_total_percent':stats([r['cpu_percent']['cpu'] for r in resource]),
            'cpu_per_core':{k:stats([r['cpu_percent'][k] for r in resource if k in r['cpu_percent']]) for k in resource[0]['cpu_percent'] if k!='cpu'},
            'gpu_percent':stats([r.get('gpu_load_percent') for r in resource]),
            'ram_used_mib':stats([(r['memory_kib']['MemTotal']-r['memory_kib']['MemAvailable'])/1024 for r in resource])}
        report['server']={'pid':last.get('pid'),'run_id':last.get('run_id'),
            'camera_receive_fps':(last['camera']['received_frames']-first['camera']['received_frames'])/span,
            'inference_fps':(last['metrics']['processed_frames']-first['metrics']['processed_frames'])/span,
            'output_fps':(last['encoder']['encoded_frames']-first['encoder']['encoded_frames'])/span,
            'cuda_errors':last.get('cuda_errors',0)-first.get('cuda_errors',0),
            'inference_errors':last.get('inference_errors',0)-first.get('inference_errors',0),
            'dropped_frames':{k:last.get('dropped_frames',{}).get(k,0)-first.get('dropped_frames',{}).get(k,0) for k in last.get('dropped_frames',{})},
            'decoder_threads':last['camera'].get('decoder_threads'),'mode':last.get('mode')}
    target=a.root/(a.viewer+'_analysis.json');target.write_text(json.dumps(report,ensure_ascii=False,indent=2))
    print(json.dumps({k:v for k,v in report.items() if k not in ['viewer_transport','stages_ms','resources']},ensure_ascii=False,indent=2))


if __name__=='__main__':main()
