#!/usr/bin/env python3
"""在本机交互终端输入密码；不在聊天或命令参数中传递。"""
import getpass
import os
from pathlib import Path

root = Path(__file__).resolve().parents[1] / 'recovery' / 'private'
root.mkdir(parents=True, exist_ok=True, mode=0o700)
os.chmod(str(root), 0o700)
target = root / 'ssh_password'
password = getpass.getpass('ysc SSH 密码（不回显）: ')
if not password or '\n' in password:
    raise SystemExit('未保存：密码为空或含换行。')
fd = os.open(str(target), os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
with os.fdopen(fd, 'w') as stream:
    stream.write(password + '\n')
print('已安全保存到本地私密目录。认证使用完毕后可删除该文件。')
