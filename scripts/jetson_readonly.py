#!/usr/bin/env python3
"""连接入口：仅身份检查和只读审计，原始输出限制为本人可读。"""
import argparse
import datetime
import os
from pathlib import Path
import subprocess

root = Path(__file__).resolve().parents[1]
parser = argparse.ArgumentParser()
parser.add_argument('mode', choices=['identity', 'audit'])
parser.add_argument('--host', default='10.119.1.171')
parser.add_argument('--user', default='ysc')
parser.add_argument('--key', type=Path)
args = parser.parse_args()
if args.host.startswith('-') or args.user.startswith('-'):
    parser.error('非法地址或用户名')
os.umask(0o077)
private = root / 'recovery/private'
private.mkdir(parents=True, exist_ok=True, mode=0o700)
stamp = datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
command = ['ssh', '-F', '/dev/null', '-o', 'UserKnownHostsFile=' + str(root / 'recovery/known_hosts'),
           '-o', 'StrictHostKeyChecking=yes', '-o', 'ConnectTimeout=8',
           '-o', 'ConnectionAttempts=1', '-o', 'NumberOfPasswordPrompts=1']
env = os.environ.copy()
if (private / 'ssh_password').is_file() and not args.key:
    env.update(SSH_ASKPASS=str(root / 'scripts/ssh_askpass.py'),
               SSH_ASKPASS_REQUIRE='force', DISPLAY=env.get('DISPLAY') or ':0', LITE3_SSH_ASKPASS='1')
    command += ['-o', 'PubkeyAuthentication=no', '-o', 'PreferredAuthentications=password']
else:
    command += ['-o', 'BatchMode=yes']
if args.key:
    command += ['-i', str(args.key), '-o', 'IdentitiesOnly=yes']
command += ['-l', args.user, args.host, 'bash --noprofile --norc -s']
if args.mode == 'identity':
    script = b'uname -a; cat /etc/os-release; hostname; id; test ! -r /proc/device-tree/model || tr "\\0" "\\n" < /proc/device-tree/model\n'
else:
    script = (root / 'scripts/jetson_readonly_audit.sh').read_bytes()
path = private / (stamp + '_' + args.mode + '.log')
with path.open('xb') as output:
    try:
        result = subprocess.run(command, input=script, stdout=output, stderr=subprocess.STDOUT,
                                env=env, start_new_session=True, timeout=150)
        code = result.returncode
    except subprocess.TimeoutExpired:
        code = 124
print('exit=%d; restricted evidence=%s' % (code, path))
raise SystemExit(code)
