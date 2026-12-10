#!/usr/bin/env python3
"""真实 UI 双视频联调；不连接导航、不发运动指令，也不启动/停止视觉服务。"""
import argparse
import json
import os
from pathlib import Path
import sys
import time
sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
from PyQt5.QtCore import QTimer
from PyQt5.QtGui import QFontDatabase,QFont
from PyQt5.QtWidgets import QApplication
from ui.window import ConsoleWindow
from ui.transport import ROOT


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--seconds',type=float,default=300)
    parser.add_argument('--fps',type=int,choices=[5,10,15,20],default=20)
    parser.add_argument('--output',type=Path,required=True);args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    app=QApplication([])
    for font in (ROOT/'dependencies/rootfs/usr/share/fonts').rglob('*.ttc'):
        index=QFontDatabase.addApplicationFont(str(font));names=QFontDatabase.applicationFontFamilies(index)
        if names:app.setFont(QFont(names[0],10));break
    w=ConsoleWindow();w.video.fps.setCurrentIndex([5,10,15,20].index(args.fps));w.show();begin=time.monotonic();stream_begin=[None];baseline=[None];last_save=[-1];history=[]
    def snapshot():
        report=w.video.report();elapsed=time.monotonic()-stream_begin[0] if stream_begin[0] is not None else 0
        row=dict(elapsed_seconds=elapsed,raw_displayed=w.video.raw.displayed,annotated_displayed=w.video.annotated.displayed,
                 raw_age=time.monotonic()-w.video.raw.last,annotated_age=time.monotonic()-w.video.annotated.last)
        history.append(row)
        (args.output/'progress.json').write_text(json.dumps(row,indent=2))
        if min(w.video.raw.displayed,w.video.annotated.displayed)>=5 and stream_begin[0] is None:
            stream_begin[0]=time.monotonic();baseline[0]=[w.video.raw.displayed,w.video.annotated.displayed]
        if stream_begin[0] is not None and int(elapsed//30)>last_save[0]:
            last_save[0]=int(elapsed//30)
            w.grab().save(str(args.output/'console_live.png'))
            for name,tile in [('raw',w.video.raw),('annotated',w.video.annotated)]:
                if tile.packet:(args.output/(name+'.jpg')).write_bytes(tile.packet['jpeg'])
        if elapsed>=args.seconds or time.monotonic()-begin>args.seconds+60:
            streamed=stream_begin[0] is not None and elapsed>=args.seconds
            report.update(duration_seconds=elapsed,requested_seconds=args.seconds,platform=app.platformName(),
                widget_visible=w.isVisible(),window_exposed=bool(w.windowHandle() and w.windowHandle().isExposed()),
                raw_fresh=time.monotonic()-w.video.raw.last<1,annotated_fresh=time.monotonic()-w.video.annotated.last<1,
                navigation_connected=w.session.connected,motion_commands_sent=False,
                continuous_frames_during_test=[w.video.raw.displayed-baseline[0][0],w.video.annotated.displayed-baseline[0][1]] if baseline[0] else [0,0])
            report['passed']=bool(streamed and report['raw_fresh'] and report['annotated_fresh']
                and min(report['continuous_frames_during_test'])>=args.seconds*3
                and max(w.video.raw.gaps or [0])<3 and max(w.video.annotated.gaps or [0])<3
                and w.video.raw.frame is not None and w.video.annotated.frame is not None and not w.session.connected)
            report['history']=history
            (args.output/'endurance.json').write_text(json.dumps(report,indent=2))
            print(json.dumps({k:v for k,v in report.items() if k!='history'}),flush=True)
            timer.stop();w.close();app.quit()
    timer=QTimer();timer.setInterval(1000);timer.timeout.connect(snapshot);timer.start()
    app.exec_()
    return 0 if (args.output/'endurance.json').exists() and json.loads((args.output/'endurance.json').read_text())['passed'] else 1

if __name__=='__main__':raise SystemExit(main())
