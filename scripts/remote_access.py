"""恢复工具内部 SSH 配置；不包含密码。"""
import os
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

def connection():
    env = os.environ.copy()
    env.update(SSH_ASKPASS=str(ROOT / 'scripts/ssh_askpass.py'), SSH_ASKPASS_REQUIRE='force',
               DISPLAY=env.get('DISPLAY') or ':0', LITE3_SSH_ASKPASS='1')
    ssh = ['ssh', '-F', '/dev/null', '-o', 'UserKnownHostsFile=' + str(ROOT / 'recovery/known_hosts'),
           '-o', 'StrictHostKeyChecking=yes', '-o', 'ConnectTimeout=8', '-o', 'ConnectionAttempts=1',
           '-o', 'NumberOfPasswordPrompts=1', '-o', 'PubkeyAuthentication=no',
           '-o', 'PreferredAuthentications=password']
    return ssh, env

def capture(script, name, timeout=120):
    os.umask(0o077)
    path = ROOT / 'recovery/private' / name
    ssh, env = connection()
    with path.open('xb') as stream:
        result = subprocess.run(ssh + ['ysc@10.119.1.171', 'bash --noprofile --norc -s'],
                                input=script.encode(), stdout=stream, stderr=subprocess.STDOUT,
                                env=env, start_new_session=True, timeout=timeout)
    print('exit=%s; restricted evidence=%s' % (result.returncode, path))
    return path
