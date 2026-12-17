#!/usr/bin/env python3
"""Compare current Jetson factory files against the stage-1 backup SHA256 baseline."""
import argparse, datetime, hashlib, json, shlex, subprocess, sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from ui.ssh_options import ssh_setup

ROBOT = 'ysc@10.119.1.171'
REMOTE_MANIFEST = r'''
import hashlib, json, os, sys
paths = json.loads(sys.argv[1])
out = {}
for base in paths:
    if os.path.isfile(base):
        items = [base]
    elif os.path.isdir(base):
        items = []
        for root, dirs, files in os.walk(base):
            dirs.sort()
            for name in sorted(files):
                items.append(os.path.join(root, name))
    else:
        out[base] = {"missing": True}
        continue
    for full in items:
        if os.path.islink(full):
            out[full] = {"symlink": os.readlink(full)}
            continue
        h = hashlib.sha256()
        with open(full, 'rb') as stream:
            for block in iter(lambda: stream.read(1 << 20), b''):
                h.update(block)
        st = os.stat(full)
        out[full] = {"sha256": h.hexdigest(), "size": st.st_size, "mtime": int(st.st_mtime),
                     "mode": st.st_mode & 0o7777}
print(json.dumps(out, sort_keys=True))
'''


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--baseline', default=str(ROOT / 'backups/factory_rtk_stage1_20261216T085926Z/remote_baseline.json'))
    ap.add_argument('--paths', default=str(ROOT / 'backups/factory_rtk_stage1_20261216T085926Z/paths.txt'))
    ap.add_argument('--baseline-build', default=str(ROOT / 'backups/factory_rtk_stage1_20261216T085926Z/remote_baseline_build.json'))
    ap.add_argument('--paths-build', default=str(ROOT / 'backups/factory_rtk_stage1_20261216T085926Z/paths_build.txt'))
    ap.add_argument('--out', default=str(ROOT / 'rtk_stage1/results/factory_integrity_final.json'))
    args = ap.parse_args()
    baseline = json.loads(Path(args.baseline).read_text())
    paths = [line.strip() for line in Path(args.paths).read_text().splitlines() if line.strip()]
    build_baseline = {}
    if Path(args.baseline_build).is_file() and Path(args.paths_build).is_file():
        build_baseline = json.loads(Path(args.baseline_build).read_text())
        paths += [line.strip() for line in Path(args.paths_build).read_text().splitlines() if line.strip()]
    combined_baseline = dict(baseline)
    combined_baseline.update(build_baseline)
    opts, env = ssh_setup(ROBOT)
    r = subprocess.run(['ssh', *opts, ROBOT,
                        'python3 -c %s %s' % (shlex.quote(REMOTE_MANIFEST), shlex.quote(json.dumps(paths)))],
                       env=env, capture_output=True, text=True, timeout=300)
    if r.returncode != 0:
        raise SystemExit('remote manifest failed: ' + r.stderr[:1000])
    current = json.loads(r.stdout)
    missing, mismatches, changed_meta, checked, extras = [], [], [], 0, []
    for full, info in sorted(combined_baseline.items()):
        cur = current.get(full)
        if info.get('missing'):
            if cur is not None and not cur.get('missing'):
                extras.append(full)
            continue
        if cur is None or cur.get('missing'):
            missing.append(full); continue
        if 'symlink' in info:
            if cur.get('symlink') != info['symlink']:
                mismatches.append(dict(path=full, expected=info['symlink'], actual=cur.get('symlink')))
            else:
                checked += 1
            continue
        if cur.get('sha256') != info.get('sha256'):
            mismatches.append(dict(path=full, expected=info.get('sha256'), actual=cur.get('sha256')))
        elif cur.get('size') != info.get('size'):
            changed_meta.append(dict(path=full, reason='size_changed'))
        else:
            checked += 1
    # new files in backed source dirs (excluding transient build logs? report for transparency)
    for full in sorted(set(current) - set(combined_baseline)):
        extras.append(full)
    result = dict(
        schema_version='rtk-stage1/factory_integrity/1',
        generated_at_utc=datetime.datetime.utcnow().strftime('%Y-%m-%dT%H:%M:%S.%f')[:-3] + 'Z',
        baseline=str(Path(args.baseline).relative_to(ROOT)),
        checked=checked, baseline_entries=len(combined_baseline),
        main_entries=len(baseline), build_supplement_entries=len(build_baseline),
        missing=missing, sha256_mismatches=mismatches, metadata_changes=changed_meta,
        extra_files=extras,
        unchanged=(not missing and not mismatches and not changed_meta),
        extra_files_note=('Extra files list is informational; uploaded runtime state or new log '
                          'files may appear outside source/install trees.'),
    )
    Path(args.out).parent.mkdir(parents=True, exist_ok=True)
    Path(args.out).write_text(json.dumps(result, indent=2, ensure_ascii=False) + '\n')
    print(json.dumps(dict(unchanged=result['unchanged'], checked=checked,
                          baseline_entries=len(combined_baseline), missing=len(missing),
                          sha256_mismatches=len(mismatches),
                          metadata_changes=len(changed_meta), extra_files=len(extras),
                          out=str(args.out)), indent=2, ensure_ascii=False))
    if mismatches:
        print(json.dumps(mismatches[:10], indent=2))
    if missing:
        print(json.dumps(missing[:10], indent=2))
    return 0 if result['unchanged'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
