#!/usr/bin/python3
"""Launch the existing UI from the desktop; raise an existing project window."""
import fcntl
import os
from pathlib import Path
import subprocess
import sys
import time

ROOT=Path(__file__).resolve().parents[1]


def existing_pids(demo=False):
    """Recognize this user's project, including instances started in a terminal."""
    result=[]
    for directory in Path('/proc').iterdir():
        if not directory.name.isdigit() or int(directory.name)==os.getpid():continue
        try:
            if directory.stat().st_uid!=os.getuid():continue
            argv=[a.decode() for a in (directory/'cmdline').read_bytes().split(b'\0') if a]
            if not any(argv[i:i+2]==['-m','ui.app'] for i in range(len(argv)-1)):continue
            if ('--demo' in argv)!=demo:continue
            if Path(os.readlink(directory/'cwd')).resolve()!=ROOT:continue
            result.append(int(directory.name))
        except (OSError,UnicodeError):continue
    return result


def activate(pids):
    if not pids:return False
    try:
        # Use the existing Ubuntu window manager, without injecting any key.
        import gi
        gi.require_version('Gtk','3.0');gi.require_version('Gdk','3.0')
        gi.require_version('GdkX11','3.0');gi.require_version('Wnck','3.0')
        from gi.repository import Gtk,Gdk,GdkX11,Wnck
        Gdk.set_allowed_backends('x11');Gtk.init([])
        screen=Wnck.Screen.get_default()
        if screen is None:return False
        deadline=time.monotonic()+2
        while time.monotonic()<deadline:
            screen.force_update()
            for window in screen.get_windows():
                if window.get_pid() not in pids:continue
                stamp=GdkX11.x11_get_server_time(Gdk.get_default_root_window())
                workspace=window.get_workspace()
                if workspace and workspace!=screen.get_active_workspace():workspace.activate(stamp)
                if window.is_minimized():window.unminimize(stamp)
                window.activate(stamp)
                while Gtk.events_pending():Gtk.main_iteration_do(False)
                # Give the window manager time to process the activation request.
                time.sleep(.08)
                return True
            while Gtk.events_pending():Gtk.main_iteration_do(False)
            time.sleep(.08)
    except (ImportError,ValueError,RuntimeError):pass
    return False


def notify(title,message):
    try:subprocess.run(['notify-send','--app-name=Lite3','--icon='+str(ROOT/'ui/assets/lite3-console.svg'),title,message],timeout=3,check=False)
    except (OSError,subprocess.TimeoutExpired):pass


def main():
    os.umask(0o077)
    demo='--demo' in sys.argv[1:]
    state=Path(os.environ.get('XDG_STATE_HOME') or Path.home()/'.local/state')/'lite3-console'
    state.mkdir(parents=True,exist_ok=True,mode=0o700)
    lock=(state/('demo.lock' if demo else 'app.lock')).open('a')
    try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    except BlockingIOError:
        if not activate(existing_pids(demo)):notify('Lite3 正在启动','应用已在运行或正在启动，请稍候。')
        return 0
    pids=existing_pids(demo)
    if pids:
        if not activate(pids):notify('Lite3 已在运行','请从任务栏切换到 Lite3 窗口；未重复启动。')
        return 0
    logfile=state/(time.strftime('%Y%m%d_%H%M%S')+'_'+str(os.getpid())+'.log')
    arguments=sys.argv[1:]
    if not arguments:arguments=['--vision','--vision-fps','30']
    try:
        with logfile.open('x') as stream:
            process=subprocess.Popen(['/usr/bin/python3','-m','ui.app']+arguments,
                cwd=str(ROOT),stdin=subprocess.DEVNULL,stdout=stream,stderr=subprocess.STDOUT)
            code=process.wait()
    except OSError as error:
        notify('Lite3 启动失败',str(error));return 1
    if code:notify('Lite3 已异常退出','启动日志：'+str(logfile))
    return code


if __name__=='__main__':raise SystemExit(main())
