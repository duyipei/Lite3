#!/usr/bin/env python3
"""Restore only explicitly backed-up RTK program/config/unit files; preserve logs."""
import json
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path


def main():
    if os.geteuid()!=0:
        print('请使用 sudo lite3-rtk-rollback [备份目录]。')
        return 2
    root=Path('/var/backups/lite3-rtk')
    backup=Path(sys.argv[1] if len(sys.argv)>1 else (root/'latest').read_text().strip()).resolve()
    if backup.parent!=root or not (backup/'manifest.json').is_file():
        print('无效的受保护备份路径。')
        return 2
    manifest=json.loads((backup/'manifest.json').read_text())
    # Remove only our added receiver outputs through the existing serial owner.
    control=Path('/opt/lite3-rtk/rtk_control.py')
    if control.exists():
        subprocess.run(['/usr/bin/python3',str(control),'restore'],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL,timeout=7)
        time.sleep(7)
    subprocess.run(['systemctl','stop','lite3-rtk-client.service'],check=True)
    allowed_roots=('/opt/lite3-rtk/','/etc/lite3/','/etc/systemd/system/lite3-rtk-','/usr/local/bin/rtk-','/usr/local/sbin/lite3-rtk-')
    for item in manifest['files']:
        path=Path(item['path'])
        if not str(path).startswith(allowed_roots):
            raise ValueError('unexpected backup target')
        if item['existed']:
            source=backup/str(path).lstrip('/')
            path.parent.mkdir(parents=True,exist_ok=True)
            shutil.copyfile(str(source),str(path))
            os.chmod(str(path),item['mode'])
            os.chown(str(path),item['uid'],item['gid'])
        elif path.is_file():
            path.unlink()
    subprocess.run(['systemctl','daemon-reload'],check=True)
    if manifest['client_was_active']:
        subprocess.run(['systemctl','start','lite3-rtk-client.service'],check=True)
    print('已恢复备份：'+str(backup)+'；定位日志保留，SSH 隧道进程未重启。')
    return 0


if __name__=='__main__':
    raise SystemExit(main())
