"""默认不连接导航控制；独立恢复视频，--demo 完全离线。"""
import argparse
import os
from pathlib import Path
import sys
import signal
from PyQt5.QtCore import QTimer,Qt
from PyQt5.QtGui import QFontDatabase,QFont,QIcon
from PyQt5.QtWidgets import QApplication
from .window import ConsoleWindow


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--demo',action='store_true')
    parser.add_argument('--connect',action='store_true',help='Connect the UI only; never sends a navigation goal')
    parser.add_argument('--map',dest='map_yaml',type=Path,help='Preselect a local map YAML')
    parser.add_argument('--vision',action='store_true',help='Start/reuse the existing Jetson vision service, then show the detection preview')
    parser.add_argument('--vision-fps',type=int,choices=[5,10,15,20,25,30],default=30)
    parser.add_argument('--screenshot',type=Path);parser.add_argument('--mapping',action='store_true')
    parser.add_argument('--quit-after',type=float)
    args=parser.parse_args()
    if args.demo and args.vision:parser.error('演示模式不能启动真实识别')
    if (args.screenshot or args.quit_after) and not args.demo:parser.error('自动截图和定时退出只用于离线演示')
    QApplication.setAttribute(Qt.AA_EnableHighDpiScaling)
    app=QApplication(sys.argv[:1]);app.setApplicationName('Lite3 Console')
    root=Path(__file__).resolve().parents[1]
    app.setDesktopFileName('lite3-console')
    app.setApplicationDisplayName('Lite3 巡检控制台')
    app.setWindowIcon(QIcon(str(root/'ui/assets/lite3-console.svg')))
    family=None
    for font in (root/'dependencies/rootfs/usr/share/fonts').rglob('*.ttc'):
        ident=QFontDatabase.addApplicationFont(str(font))
        names=QFontDatabase.applicationFontFamilies(ident)
        if names:family=names[0];break
    app.setFont(QFont(family or 'Sans Serif',10))
    window=ConsoleWindow(args.demo);window.show()
    if args.map_yaml:
        path=args.map_yaml.resolve(strict=True)
        if path not in window.map_entries:window.map_entries.append(path);window.map_combo.addItem(path.stem)
        window.map_combo.setCurrentIndex(window.map_entries.index(path))
    if args.connect and not args.demo:
        QTimer.singleShot(200,window.connect_robot)
        window.startup_verify_timer=QTimer(window);window.startup_verify_timer.setInterval(250)
        def verify_connected_map():
            if window.session.fresh and window.session.selected:
                window.startup_verify_timer.stop();window.verify_map()
        window.startup_verify_timer.timeout.connect(verify_connected_map);window.startup_verify_timer.start()
    def stop_viewer(*unused):
        if window.mapping_process.active:
            window.log('建图批次仍在运行，请在建图页结束并等待保存。')
            return
        window.manual.shutdown()
        window.video.shutdown();window.battery.shutdown();window.link.close();app.quit()
    signal.signal(signal.SIGTERM,stop_viewer);signal.signal(signal.SIGINT,stop_viewer)
    app.aboutToQuit.connect(window.video.shutdown)
    app.aboutToQuit.connect(window.battery.shutdown)
    app.aboutToQuit.connect(window.manual.shutdown)
    window.video.fps.setCurrentIndex(window.video.rates.index(args.vision_fps))
    # VisionPanel restores its owned detector before opening the tunnel.
    # --vision remains accepted for existing launch commands; do not start a
    # second concurrent SSH ensure while the first cold startup is in progress.
    if args.mapping:QTimer.singleShot(400,lambda:window.page('mapping'))
    if args.screenshot:
        args.screenshot.parent.mkdir(parents=True,exist_ok=True)
        QTimer.singleShot(1600,lambda:window.grab().save(str(args.screenshot)))
    if args.quit_after:QTimer.singleShot(int(args.quit_after*1000),app.quit)
    return app.exec_()

if __name__=='__main__':raise SystemExit(main())
