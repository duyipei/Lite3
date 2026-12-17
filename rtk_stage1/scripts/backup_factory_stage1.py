#!/usr/bin/env python3
"""Stage-1 factory backup + SHA256 baseline (VM side, read-only on Jetson)."""
import argparse, datetime, hashlib, json, os, shlex, subprocess, sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from ui.ssh_options import ssh_setup

ROBOT = 'ysc@10.119.1.171'
DIRS = [
    '/home/ysc/lite_cog_ros2/slam/src/faster_lio',
    '/home/ysc/lite_cog_ros2/slam/src/faster_lio_interface',
    '/home/ysc/lite_cog_ros2/slam/install/faster_lio',
    '/home/ysc/lite_cog_ros2/slam/src/pcd2grid',
    '/home/ysc/lite_cog_ros2/nav/src/hdl_localization',
    '/home/ysc/lite_cog_ros2/nav/install/hdl_localization',
    '/home/ysc/lite_cog_ros2/nav/src/dr_nav2',
    '/home/ysc/lite_cog_ros2/system/scripts',
    '/home/ysc/lite_cog_ros2/system/map',
    '/home/ysc/lite_cog_ros2/driver/mid360_ws/src',
    '/home/ysc/lite_cog_ros2/driver/mid360_ws/install/livox_ros_driver2/share/livox_ros_driver2/launch_ROS2',
    '/home/ysc/lite_cog_ros2/driver/mid360_ws/install/livox_ros_driver2/share/livox_ros_driver2/config',
    '/home/ysc/lite_cog_ros2/driver/mid360_ws/install/livox_ros_driver2/lib',
    '/opt/lite3-rtk',
]
FILES = [
    '/etc/systemd/system/lite3-rtk-client.service',
    '/etc/systemd/system/lite3-rtk-tunnel.service',
    '/etc/systemd/system/transfer_ros2.service',
    '/etc/systemd/system/realsense_ros2.service',
    '/home/ysc/lite3_patrol_project/navigation/start_factory_mapping_named.sh',
    '/home/ysc/lite3_patrol_project/scripts/factory_named_maps.py',
]

REMOTE_MANIFEST = r'''
import hashlib, json, os, sys
paths = json.loads(sys.argv[1])
out = {}
for base in paths:
    if os.path.isfile(base):
        items = [(base, base)]
    elif os.path.isdir(base):
        items = []
        for root, dirs, files in os.walk(base):
            dirs.sort()
            for name in sorted(files):
                full = os.path.join(root, name)
                items.append((full, full))
    else:
        out[base] = {"missing": True}
        continue
    for full, _ in items:
        if os.path.islink(full):
            out[full] = {"symlink": os.readlink(full)}
            continue
        h = hashlib.sha256()
        with open(full, 'rb') as stream:
            for block in iter(lambda: stream.read(1 << 20), b''):
                h.update(block)
        st = os.stat(full)
        out[full] = {"sha256": h.hexdigest(), "size": st.st_size, "mtime": int(st.st_mtime), "mode": st.st_mode & 0o7777}
print(json.dumps(out, sort_keys=True))
'''

def sha256_file(path):
    h = hashlib.sha256()
    with open(path, 'rb') as stream:
        for block in iter(lambda: stream.read(1 << 20), b''):
            h.update(block)
    return h.hexdigest()

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--timeout', type=int, default=900)
    ap.add_argument('--skip-copy', action='store_true')
    args = ap.parse_args()
    stamp = datetime.datetime.utcnow().strftime('%Y%m%dT%H%M%SZ')
    backup = ROOT / 'backups' / ('factory_rtk_stage1_' + stamp)
    rootfs = backup / 'rootfs'
    rootfs.mkdir(parents=True, exist_ok=False)
    opts, env = ssh_setup(ROBOT)
    ssh_cmd = 'ssh ' + ' '.join(shlex.quote(o) for o in opts)
    all_paths = DIRS + FILES
    (backup / 'paths.txt').write_text('\n'.join(all_paths) + '\n')
    # remote manifest (source of truth baseline)
    remote = subprocess.run(opts and ['ssh', *opts, ROBOT,
                            'python3 -c %s %s' % (shlex.quote(REMOTE_MANIFEST), shlex.quote(json.dumps(all_paths)))],
                            env=env, capture_output=True, text=True, timeout=300)
    if remote.returncode != 0:
        raise SystemExit('remote manifest failed: ' + remote.stderr[:2000])
    manifest = json.loads(remote.stdout)
    (backup / 'remote_baseline.json').write_text(json.dumps(manifest, indent=1, sort_keys=True) + '\n')
    copied = []
    if not args.skip_copy:
        for p in all_paths:
            info = manifest.get(p, {})
            if info.get('missing'):
                print('MISSING on robot:', p); continue
            dest = rootfs / p.lstrip('/')
            dest.parent.mkdir(parents=True, exist_ok=True)
            if p in FILES:
                cmd = ['rsync', '-a', '--numeric-ids', '-e', ssh_cmd, ROBOT + ':' + p, str(dest)]
            else:
                dest.mkdir(parents=True, exist_ok=True)
                cmd = ['rsync', '-a', '--numeric-ids', '-e', ssh_cmd, ROBOT + ':' + p + '/', str(dest) + '/']
            r = subprocess.run(cmd, env=env, capture_output=True, text=True, timeout=args.timeout)
            print('rsync', p, 'rc=', r.returncode, r.stderr[-300:] if r.returncode else '')
            copied.append(p)
    # local verification of copied files vs remote manifest
    mismatches, missing_local, checked, total_bytes = [], [], 0, 0
    for full, info in manifest.items():
        if info.get('missing'):
            continue
        rel = full.lstrip('/')
        local = rootfs / rel
        if 'symlink' in info:
            if not local.is_symlink() or os.readlink(local) != info['symlink']:
                mismatches.append(full)
            checked += 1
            continue
        if not local.is_file():
            missing_local.append(full)
            continue
        checked += 1
        total_bytes += info['size']
        if sha256_file(local) != info['sha256']:
            mismatches.append(full)
    lines = []
    for full in sorted(manifest):
        info = manifest[full]
        if info.get('missing'):
            continue
        if 'symlink' in info:
            lines.append('%s  %s -> %s' % ('SYMLINK', full.lstrip('/'), info['symlink']))
        else:
            lines.append('%s  %s' % (info['sha256'], full.lstrip('/')))
    (backup / 'manifest.sha256').write_text('\n'.join(lines) + '\n')
    summary = {
        'backup_dir': str(backup.relative_to(ROOT)),
        'timestamp_utc': stamp, 'robot': ROBOT,
        'source_paths': all_paths,
        'file_count': checked, 'total_bytes': total_bytes,
        'missing_on_robot': [p for p, i in manifest.items() if i.get('missing')],
        'local_missing': missing_local, 'sha256_mismatches': mismatches,
        'verified': (not missing_local and not mismatches),
        'manifest': str((backup / 'manifest.sha256').relative_to(ROOT)),
        'remote_baseline': str((backup / 'remote_baseline.json').relative_to(ROOT)),
    }
    (backup / 'result.json').write_text(json.dumps(summary, indent=2, ensure_ascii=False) + '\n')
    print(json.dumps(summary, indent=2, ensure_ascii=False))
    return 0 if summary['verified'] else 1

if __name__ == '__main__':
    raise SystemExit(main())
