#!/usr/bin/env python3
"""仅由 OpenSSH askpass 调用，不得直接在终端运行。"""
import os
import sys
from pathlib import Path

if not os.environ.get('LITE3_SSH_ASKPASS'):
    raise SystemExit('仅供恢复脚本内部调用。')
if len(sys.argv) != 2 or 'password:' not in sys.argv[1].lower():
    raise SystemExit('拒绝非密码提示。')
path = Path(__file__).resolve().parents[1] / 'recovery/private/ssh_password'
if path.is_symlink() or path.stat().st_mode & 0o077 or path.stat().st_uid != os.getuid():
    raise SystemExit('密码文件权限不安全。')
sys.stdout.write(path.read_text())
