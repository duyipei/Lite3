"""Exercise real console widgets in a control-disabled TEST_ONLY instance."""
import argparse
from collections import deque
import json
import os
from pathlib import Path
import signal
import resource
import sys
import time

import numpy as np
from PyQt5.QtCore import QEvent,QObject,QTimer
from PyQt5.QtWidgets import QApplication

from stress_test.core import ROOT,UI_MAX_CELLS,generate_case,virtual_cloud,write_json
from ui.backend.factory_rviz_state import load_local_map
from ui.backend.console_cloud import encode_cloud,decode_cloud
from ui.window import ConsoleWindow
from ui.video import LatestDecodedClient


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--case',required=True);parser.add_argument('--output',required=True)
    parser.add_argument('--seconds',type=float,default=60);parser.add_argument('--workload',choices=['map-and-cloud','cloud-only'],default='map-and-cloud')
    parser.add_argument('--video-port',type=int);args=parser.parse_args()
    case=json.loads(Path(args.case).read_text());output=Path(args.output);output.mkdir(parents=True,exist_ok=True)
    begin=time.monotonic();load_begin=begin;parent_pid=os.getppid()
    report=dict(test_only=True,case=case,workload=args.workload,motion_commands_sent=False,
                navigation_actions_sent=False,video_source='real Jetson annotated stream' if args.video_port else 'not_connected',
                display_points_limit=4000,map_load_ms=None,render_scope='actual Qt widgets; synthetic display input; no ROS deserialization measurement')
    if args.workload=='map-and-cloud' and case['cells']>UI_MAX_CELLS:
        # Exercise the real loader's limit using the generated PGM, not a mocked exception.
        path=generate_case(case,output/'dataset')
        report['prepare_map_ms']=(time.monotonic()-begin)*1000;load_begin=time.monotonic()
        try:load_local_map(path)
        except ValueError as error:
            report.update(status='capacity_rejected',reason=str(error),map_load_ms=(time.monotonic()-load_begin)*1000,
                          video_check='not_exercised_capacity_rejected')
            write_json(output/'result.json',report);return 2
        raise RuntimeError('Expected real UI cell guard to reject this case')
    if args.workload=='map-and-cloud':path=generate_case(case,output/'dataset')
    else:path=Path(case['source']['yaml'])
    report['prepare_map_ms']=(time.monotonic()-begin)*1000;load_begin=time.monotonic()
    local=load_local_map(path);report['map_load_ms']=(time.monotonic()-load_begin)*1000
    app=QApplication([]);window=ConsoleWindow(demo=True)
    # The offline transport is retained solely to disable every hardware action.
    window.link.connect_robot=lambda *a:None;window.link.timer.stop()
    def forbid(*a,**kw):raise ValueError('TEST_ONLY: robot control is disabled')
    window.session.send=forbid
    window.setWindowTitle('Lite3 压力测试 · TEST_ONLY · '+case['label'])
    window.notice.setText('压力测试：地图/点云为复制扩展数据；机器人操作全部禁用。')
    window.connect_button.setEnabled(False);window.action_panel.setEnabled(False)
    window.manual.shutdown();window.battery.shutdown();window.video.timer.stop();window.video.performance_timer.stop()
    window.canvas.set_map(local);window.session.selected=(case['label'],local)
    window.page('mapping' if args.workload=='cloud-only' else 'navigation')
    window.canvas.allow_nav_cloud=True;window.show()
    sample_begin=time.monotonic_ns();data=virtual_cloud(case);report['virtual_sample_ms']=(time.monotonic_ns()-sample_begin)/1e6
    kind='mapping' if args.workload=='cloud-only' else 'navigation'
    encode_begin=time.monotonic_ns();payload=dict(count=len(data),xyz=encode_cloud(data));report['encode_ms']=(time.monotonic_ns()-encode_begin)/1e6
    frame='camera_init' if kind=='mapping' else 'map'
    cloud_times=[];jitters=[];last_tick=[time.monotonic()];cloud_count=[0];paints=deque(maxlen=20000)
    class PaintProbe(QObject):
        def eventFilter(self,obj,event):
            if event.type()==QEvent.Paint:paints.append(time.monotonic())
            return False
    probe=PaintProbe(window);window.canvas.installEventFilter(probe)
    client=LatestDecodedClient(args.video_port) if args.video_port else None
    if client:client.start()
    history=[];outage=[None];outages=[];ever_video=[False];started=time.monotonic();last_sample=[started];run_ids=[]
    stage_file=output/'heartbeat.json';finished=[False]
    def finish(reason='completed'):
        if finished[0]:return
        finished[0]=True
        timer.stop();cloud_timer.stop();sampler.stop()
        now=time.monotonic()
        if outage[0] is not None:outages.append(dict(start=outage[0]-started,duration=now-outage[0],recovered=False))
        if client:client.close()
        video=window.video.annotated.report()
        points=window.canvas.history if kind=='mapping' and window.canvas.history is not None else data
        projected=window.canvas.project(points)
        visible=int(((projected[:,0]>=0)&(projected[:,0]<window.canvas.width())&(projected[:,1]>=0)&(projected[:,1]<window.canvas.height())).sum())
        report.update(status=reason,duration_seconds=now-started,platform=app.platformName(),
            actual_window_exposed=bool(window.windowHandle() and window.windowHandle().isExposed()),
            physical_display_tested=app.platformName() not in ('offscreen','minimal') and bool(window.windowHandle() and window.windowHandle().isExposed()),
            cloud_frames=cloud_count[0],canvas_paint_fps=(len(paints)-1)/(paints[-1]-paints[0]) if len(paints)>1 else 0,
            ui_peak_rss_mb=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss/1024,
            retained_cloud_points=len(points),visible_cloud_points=visible,viewport_scale=window.canvas.scale,
            gui_timer_lag_ms={k:float(f(jitters)) if jitters else None for k,f in [('mean',np.mean),('p95',lambda v:np.percentile(v,95)),('p99',lambda v:np.percentile(v,99)),('max',max)]},
            cloud_delivery_ms_mean=float(np.mean(cloud_times)) if cloud_times else None,
            video=video,video_received=bool(ever_video[0]),video_outages=outages,
            video_check='not_requested' if not client else 'baseline_stream_unavailable' if not ever_video[0] else 'interrupted' if outages else 'continuous',
            client_errors=client.errors if client else None,client_stale=client.stale if client else None,
            clock_sync=client.clock_sync if client else None,detector_run_ids=run_ids,
            dropped_frames=dict(receive_pending=client.dropped_pending,decode_pending=client.dropped_decoded) if client else None,
            video_latency_scope='decoded camera receive to Qt paint; conservative upper bound if clocks unverified; exposure/encoder delay excluded',
            disconnect_gap_threshold_seconds=1.)
        window.grab().save(str(output/'TEST_ONLY.png'));write_json(output/'result.json',report)
        window.timer.stop();window.session.disconnect();window.session.uncertain=False;window.close();app.quit()
    def sample():
        now=time.monotonic();last_sample[0]=now
        if client:
            fresh=ever_video[0] and now-window.video.annotated.last<1
            if ever_video[0] and not fresh and outage[0] is None:outage[0]=now
            elif fresh and outage[0] is not None:
                outages.append(dict(start=outage[0]-started,duration=now-outage[0],recovered=True));outage[0]=None
        row=dict(elapsed=now-started,cloud_frames=cloud_count[0],video_frames=window.video.annotated.displayed,
                 video_age=now-window.video.annotated.last if ever_video[0] else None,
                 gui_lag_ms_max=max(jitters or [0]))
        if window.video.annotated.packet:
            row.update({k:window.video.annotated.packet.get(k) for k in ('inference_fps','gpu_ms','detection_ms','run_id')})
        write_json(stage_file,row)
        with (output/'ui_samples.jsonl').open('a') as stream:stream.write(json.dumps(row)+'\n')
        if now-started>=args.seconds:finish()
    def tick():
        if os.getppid()!=parent_pid:finish('controller_process_disappeared');return
        now=time.monotonic();jitters.append(max(0,(now-last_tick[0]-.02)*1000));last_tick[0]=now
        if client:
            packet=client.take_latest()
            if packet and window.video.annotated.accept(packet):
                ever_video[0]=True
                if not run_ids or run_ids[-1]!=packet['run_id']:run_ids.append(packet['run_id'])
            window.video.annotated.clear_if_stale()
    def cloud():
        start=time.monotonic_ns();window.canvas.cloud(kind,decode_cloud(payload),frame)
        cloud_times.append((time.monotonic_ns()-start)/1e6);cloud_count[0]+=1
    timer=QTimer();timer.setInterval(20);timer.timeout.connect(tick);timer.start()
    cloud_timer=QTimer();cloud_timer.setInterval(400);cloud_timer.timeout.connect(cloud);cloud_timer.start();cloud()
    sampler=QTimer();sampler.setInterval(1000);sampler.timeout.connect(sample);sampler.start()
    for sig in (signal.SIGINT,signal.SIGTERM):signal.signal(sig,lambda *_:finish('stopped_by_parent'))
    app.exec_();return 0


if __name__=='__main__':raise SystemExit(main())
