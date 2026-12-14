"""Real Qt paint timestamps and bounded viewer samples; never connects navigation."""
import argparse,json,sys,time,os,importlib.util
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT))
if os.environ.get('LITE3_BASELINE_SOURCE'):
    old=Path(os.environ['LITE3_BASELINE_SOURCE'])
    for name,path in [('vision.scripts.preview_client',old/'vision/scripts/preview_client.py'),('ui.video',old/'ui/video.py')]:
        spec=importlib.util.spec_from_file_location(name,path);module=importlib.util.module_from_spec(spec)
        sys.modules[name]=module;spec.loader.exec_module(module)
from PyQt5.QtCore import QTimer,QObject,QEvent
from PyQt5.QtGui import QFontDatabase,QFont
from PyQt5.QtWidgets import QApplication
from ui.window import ConsoleWindow


def main():
    p=argparse.ArgumentParser();p.add_argument('--seconds',type=float,default=60);p.add_argument('--output',type=Path,required=True)
    a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False)
    app=QApplication([])
    for font in (ROOT/'dependencies/rootfs/usr/share/fonts').rglob('*.ttc'):
        names=QFontDatabase.applicationFontFamilies(QFontDatabase.addApplicationFont(str(font)))
        if names:app.setFont(QFont(names[0],10));break
    w=ConsoleWindow();w.setWindowTitle('Lite3 · 视觉性能测量（不连接导航控制）');w.connect_button.setEnabled(False)
    w.show();tile=w.video.annotated;start=time.monotonic_ns();rows=[];seen=set();first=[None];done=[False];flushed=[0]
    class Paints(QObject):
        def eventFilter(self,watched,event):
            if event.type()==QEvent.Paint and tile.packet and tile.frame is not None:
                key=(tile.packet['run_id'],tile.packet['sequence'])
                if key not in seen:
                    now=time.monotonic_ns();seen.add(key);first[0]=first[0] or now
                    rows.append(dict(run_id=key[0],sequence=key[1],paint_wall_ns=time.time_ns(),paint_monotonic_ns=now,
                        age_upper_bound_ms=(tile.packet['age_seconds']+now/1e9-tile.packet['received_monotonic'])*1000,
                        inference_fps=tile.packet['inference_fps'],gpu_ms=tile.packet['gpu_ms'],jpeg_bytes=len(tile.packet['jpeg']),
                        capture_wall_ns=tile.packet.get('capture_wall_ns'),network_age_ms=tile.packet.get('network_age_ms'),
                        clock_sync=tile.packet.get('clock_sync'),timings=tile.packet.get('timings')))
            return False
    paints=Paints(w);tile.image.installEventFilter(paints)
    def tick():
        elapsed=(time.monotonic_ns()-(first[0] or start))/1e9
        (a.output/'progress.json').write_text(json.dumps(dict(elapsed_seconds=elapsed,painted=len(rows),video=w.video.report()),ensure_ascii=False,indent=2))
        with (a.output/'paint_samples.jsonl').open('a') as stream:
            for row in rows[flushed[0]:]:stream.write(json.dumps(row)+'\n')
        flushed[0]=len(rows)
        if elapsed>=a.seconds and first[0] or (time.monotonic_ns()-start)/1e9>a.seconds+120:
            if done[0]:return
            done[0]=True;timer.stop();w.grab().save(str(a.output/'viewer.png'))
            report=dict(scope='REAL_CAMERA_JETSON_TO_QT_PAINT; exposure latency not directly observed',painted=len(rows),
                duration_seconds=elapsed,paint_fps=(len(rows)-1)/((rows[-1]['paint_monotonic_ns']-rows[0]['paint_monotonic_ns'])/1e9) if len(rows)>1 else 0,
                video=w.video.report(),navigation_connected=w.session.connected,motion_commands_sent=False,
                platform=app.platformName(),window_exposed=bool(w.windowHandle() and w.windowHandle().isExposed()),
                fresh_at_end=tile.frame is not None and time.monotonic()-tile.last<.3,rows=rows)
            (a.output/'viewer.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
            print(json.dumps({k:v for k,v in report.items() if k!='rows'},ensure_ascii=False),flush=True)
            w.close();app.quit()
    timer=QTimer();timer.setInterval(5000);timer.timeout.connect(tick);timer.start()
    app.aboutToQuit.connect(w.battery.shutdown);app.aboutToQuit.connect(w.video.shutdown);app.exec_()


if __name__=='__main__':main()
