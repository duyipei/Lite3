#!/usr/bin/python3
"""Install per-user menu/desktop launchers; no root or robot changes."""
import os
from pathlib import Path
import shutil
import subprocess
import time

ROOT=Path(__file__).resolve().parents[1]


def main():
    home=Path.home();applications=Path(os.environ.get('XDG_DATA_HOME') or home/'.local/share')/'applications'
    applications.mkdir(parents=True,exist_ok=True)
    try:
        desktop=Path(subprocess.check_output(['xdg-user-dir','DESKTOP'],text=True).strip())
    except (OSError,subprocess.CalledProcessError):desktop=home/'Desktop'
    if desktop==home:raise SystemExit('桌面目录未配置；未将快捷方式写入用户主目录')
    desktop.mkdir(parents=True,exist_ok=True)
    script=ROOT/'scripts/launch_desktop_app.py';icon=ROOT/'ui/assets/lite3-console.svg'
    # Desktop Exec has its own quoting rules, independent of shell quoting.
    quote=lambda s:'"'+str(s).replace('\\','\\\\\\\\').replace('"','\\\\"').replace('`','\\\\`').replace('$','\\\\$').replace('%','%%')+'"'
    value=('''[Desktop Entry]
Version=1.0
Type=Application
Name=Lite3 巡检控制台
Comment=原厂建图与导航、地图管理及实时识别画面
Exec=/usr/bin/python3 %s
TryExec=/usr/bin/python3
Path=%s
Icon=%s
Terminal=false
StartupNotify=true
StartupWMClass=Lite3 Console
Categories=Science;
Keywords=Lite3;巡检;建图;导航;机器人;
'''%(quote(script),ROOT,icon))
    destinations=[applications/'lite3-console.desktop',desktop/'Lite3 巡检控制台.desktop']
    backup=None
    for target in destinations:
        if target.exists():
            if backup is None:
                backup=ROOT/'backups'/('desktop_shortcuts_'+time.strftime('%Y%m%d_%H%M%S'));backup.mkdir()
            shutil.copy2(target,backup/(('menu_' if target.parent==applications else 'desktop_')+target.name))
        target.write_text(value);target.chmod(0o755 if target.parent==desktop else 0o644)
        subprocess.run(['desktop-file-validate',str(target)],check=True)
        print('已安装：'+str(target))
    subprocess.run(['update-desktop-database',str(applications)],check=True)
    trusted=subprocess.run(['gio','set',str(destinations[1]),'metadata::trusted','true'],capture_output=True,text=True)
    if trusted.returncode:print('桌面信任标记未写入；首次右键桌面图标选择“允许启动”。')
    else:print('桌面快捷方式已允许启动。')


if __name__=='__main__':main()
