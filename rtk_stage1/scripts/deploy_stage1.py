#!/usr/bin/env python3
"""Deploy stage-1 sources to Jetson and build the independent overlay workspace."""
import argparse, json, shlex, subprocess, sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from ui.ssh_options import ssh_setup

ROBOT = 'ysc@10.119.1.171'
REMOTE_PROJECT = '/home/ysc/lite3_patrol_project'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--build', action='store_true')
    ap.add_argument('--skip-sync', action='store_true')
    args = ap.parse_args()
    opts, env = ssh_setup(ROBOT)
    ssh_cmd = 'ssh ' + ' '.join(shlex.quote(o) for o in opts)
    def ssh(script, timeout=600):
        r = subprocess.run(['ssh', *opts, ROBOT, script], env=env, capture_output=True, text=True, timeout=timeout)
        return r
    r = ssh('mkdir -p %s/rtk_stage1/{config,scripts,launch,tests,docs,maps,results} %s/rtk_stage1_ws/src %s/scripts' %
            (REMOTE_PROJECT, REMOTE_PROJECT, REMOTE_PROJECT), timeout=30)
    print('mkdir rc', r.returncode, r.stderr[-300:])
    if not args.skip_sync:
        pairs = [
            ('rtk_stage1/config/', REMOTE_PROJECT + '/rtk_stage1/config/'),
            ('rtk_stage1/scripts/', REMOTE_PROJECT + '/rtk_stage1/scripts/'),
            ('rtk_stage1/launch/', REMOTE_PROJECT + '/rtk_stage1/launch/'),
            ('rtk_stage1/tests/', REMOTE_PROJECT + '/rtk_stage1/tests/'),
            ('rtk_stage1_ws/src/', REMOTE_PROJECT + '/rtk_stage1_ws/src/'),
        ]
        for src, dest in pairs:
            src_path = str(ROOT / src).rstrip('/') + '/'
            cmd = ['rsync', '-a', '--delete', '--exclude', '__pycache__', '--exclude', '*.pyc',
                   '-e', ssh_cmd, src_path, ROBOT + ':' + dest]
            r = subprocess.run(cmd, env=env, capture_output=True, text=True, timeout=300)
            print('rsync', src, 'rc=', r.returncode, r.stderr[-300:] if r.returncode else '')
            if r.returncode:
                raise SystemExit('rsync failed: ' + src)
        for name in ('factory_rtk_mapping.sh', 'factory_rtk_navigation.sh'):
            cmd = ['rsync', '-a', '-e', ssh_cmd, str(ROOT / 'scripts' / name),
                   ROBOT + ':' + REMOTE_PROJECT + '/scripts/' + name]
            r = subprocess.run(cmd, env=env, capture_output=True, text=True, timeout=60)
            print('rsync script', name, 'rc=', r.returncode, r.stderr[-300:] if r.returncode else '')
        r = ssh('chmod +x %s/rtk_stage1/scripts/*.py %s/scripts/factory_rtk_*.sh' % (REMOTE_PROJECT, REMOTE_PROJECT), timeout=30)
    if args.build:
        build_cmd = (
            "set -eo pipefail\n"
            "cd /home/ysc/lite3_patrol_project/rtk_stage1_ws\n"
            "source /opt/ros/foxy/setup.bash\n"
            "export MAKEFLAGS=-j2\n"
            "colcon build --packages-select faster_lio_interface --event-handlers console_cohesion+\n"
            "source /home/ysc/lite3_patrol_project/rtk_stage1_ws/install/setup.bash\n"
            "colcon build --packages-select faster_lio rtk_stage1 --event-handlers console_cohesion+\n"
            "echo BUILD_OK\n"
        )
        r = ssh(build_cmd, timeout=900)
        log = ROOT / 'rtk_stage1' / 'results' / 'deploy_build.log'
        log.write_text(r.stdout + '\n--- STDERR ---\n' + r.stderr)
        print('build rc', r.returncode, 'log', log)
        print(r.stdout[-2500:])
        print(r.stderr[-2500:])
        if r.returncode:
            raise SystemExit(1)
    print('deploy done')


if __name__ == '__main__':
    main()
