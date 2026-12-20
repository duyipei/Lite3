"""Offline tests for the standalone outdoor RTK factory mapping backup CLI."""
import argparse
from contextlib import contextmanager, redirect_stderr, redirect_stdout
import hashlib
import io
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts import factory_mapping as fm
from scripts import factory_rtk_mapping_backup as backup
from ui import map_workflow as flow

PCD = (b'FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nWIDTH 1\nHEIGHT 1\n'
       b'POINTS 1\nDATA binary\n' + bytes(12))
ROBOT = 'fixture@offline'


@contextmanager
def fake_connection(*args, **kwargs):
    yield SimpleNamespace(robot=ROBOT, options=[], env=os.environ.copy())


def pcd_sha():
    return hashlib.sha256(PCD).hexdigest()


def write_manifest(root, name, state):
    root = Path(root)
    root.mkdir(parents=True, exist_ok=True)
    (root / 'manifest.json').write_text(json.dumps(state, ensure_ascii=False))


class RTKMappingBackupTests(unittest.TestCase):
    def test_start_requires_explicit_outdoor_confirmation(self):
        result = subprocess.run(
            [sys.executable, str(ROOT / 'scripts/factory_rtk_mapping_backup.py'),
             'start', 'backup_outdoor_guard'],
            cwd=ROOT, capture_output=True, text=True, timeout=30)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('仅限室外', result.stderr)
        self.assertNotIn('Traceback', result.stderr)

    def test_start_requires_interactive_terminal(self):
        with tempfile.TemporaryDirectory() as tmp, \
                patch.object(backup, 'STORE', Path(tmp) / 'store'), \
                patch.object(backup.sys.stdin, 'isatty', return_value=False):
            err = io.StringIO()
            with redirect_stderr(err):
                code = backup.main(['start', 'backup_no_tty', '--outdoor'])
            self.assertEqual(code, 2)
            self.assertIn('交互式终端', err.getvalue())

    def test_start_wires_rtk_pipe_and_save_command(self):
        with tempfile.TemporaryDirectory() as tmp:
            store = Path(tmp) / 'store'
            calls = []

            def fake_run_batch(root_arg, name, options, resume, *, report=None,
                               commands=None, rtk=False, rtk_outdoor=False):
                calls.append(dict(root=root_arg, name=name, resume=resume,
                                  commands=commands, rtk=rtk, rtk_outdoor=rtk_outdoor,
                                  report=report))
                self.assertTrue(callable(report))
                self.assertIsNotNone(commands)
                self.assertIsInstance(commands.fileno(), int)
                report('SCANNING', 'fixture')
                return str(Path(root_arg) / 'output' / (name + '.yaml'))

            out = io.StringIO()
            with patch.object(backup, 'STORE', store), \
                    patch.object(backup, 'workspace_ready', return_value=True), \
                    patch.object(backup.fm, 'connection', fake_connection), \
                    patch.object(backup.fm, 'run_batch', side_effect=fake_run_batch), \
                    patch.object(backup, 'backup_final_safe', return_value=None), \
                    patch('builtins.input', return_value=''), \
                    patch.object(backup.sys, 'stdin',
                                 SimpleNamespace(isatty=lambda: True)), \
                    redirect_stdout(out):
                code = backup.cmd_start(argparse.Namespace(
                    name='backup_start_test', outdoor=True, robot=ROBOT, key=''))
            self.assertEqual(code, 0)
            self.assertEqual(len(calls), 1)
            self.assertFalse(calls[0]['resume'])
            self.assertTrue(calls[0]['rtk'])
            self.assertTrue(calls[0]['rtk_outdoor'])

    def test_backup_raw_and_final_copy_verified_data(self):
        with tempfile.TemporaryDirectory() as tmp:
            store = Path(tmp) / 'store'
            root = store / 'field_map'
            backup_root = store / '.raw_backups'
            (root / 'input').mkdir(parents=True)
            (root / 'output').mkdir(parents=True)
            (root / 'rtk').mkdir(parents=True)
            (root / 'sync').mkdir(parents=True)
            (root / 'input' / 'field_map.pcd').write_bytes(PCD)
            (root / 'output' / 'field_map.pgm').write_bytes(b'P5\n1 1\n255\n\x00')
            (root / 'output' / 'field_map.yaml').write_text(
                'image: field_map.pgm\nresolution: 0.05\norigin: [0, 0, 0]\n')
            (root / 'rtk' / 'map_georeference.yaml').write_text('status: VALID\n')
            (root / 'rtk' / 'result.json').write_text(json.dumps(dict(
                ok=True, status='VALID', reasons=[], assumptions=['extrinsics_confirmed_false'])))
            batch = 'factory_named_mapping_field_map_20261217_100000_123'
            files = {
                'field_map.pcd': {'bytes': len(PCD), 'sha256': pcd_sha()},
                'field_map.pgm': {'bytes': (root / 'output' / 'field_map.pgm').stat().st_size,
                                  'sha256': flow.digest(root / 'output' / 'field_map.pgm')},
                'field_map.yaml': {'bytes': (root / 'output' / 'field_map.yaml').stat().st_size,
                                   'sha256': flow.digest(root / 'output' / 'field_map.yaml')},
            }
            (root / 'sync' / 'sync_result.json').write_text(json.dumps(dict(
                name='field_map', batch=batch, files=files)))
            state = dict(
                name='field_map', robot=ROBOT, ticket='a' * 32, stage='COMPLETED',
                batch=batch,
                artifact=dict(name='field_map', batch=batch,
                              path='/home/ysc/lite3_patrol_project/results/' + batch + '/field_map.pcd',
                              sha256=pcd_sha(), bytes=len(PCD), points=1),
                rtk=dict(enabled=True, outdoor_confirmed=True, token='a' * 32,
                         finalized=True, remote_dir='/remote/rtk/field_map_' + 'a' * 32,
                         result=dict(ok=True, status='VALID')))
            write_manifest(root, 'field_map', state)
            remote_recorded = Path(tmp) / 'remote_recorded'
            remote_recorded.mkdir()
            (remote_recorded / 'odometry.jsonl').write_text('{"pose": 1}\n')
            (remote_recorded / 'fix.jsonl').write_text('{"fix": 1}\n')
            remote_meta = Path(tmp) / 'remote_meta'
            remote_meta.mkdir()
            (remote_meta / 'metadata.json').write_text('{"map_id": "field_map"}')
            (remote_meta / 'stop_result.json').write_text('{"ok": true}')

            def fake_scp_download(link, remote_path, local_path, recursive=False, check=True):
                local_path = Path(local_path)
                remote_path = str(remote_path)
                if remote_path.endswith('/recorded'):
                    local_path.mkdir(parents=True)
                    for item in remote_recorded.iterdir():
                        shutil.copyfile(item, local_path / item.name)
                    return subprocess.CompletedProcess([], 0, '', '')
                name = Path(remote_path).name
                source = remote_meta / name
                if source.is_file():
                    local_path.parent.mkdir(parents=True, exist_ok=True)
                    shutil.copyfile(source, local_path)
                    return subprocess.CompletedProcess([], 0, '', '')
                return subprocess.CompletedProcess([], 1, '', 'missing')

            options = SimpleNamespace(robot=ROBOT, options=[], env=os.environ.copy())
            with patch.object(backup, 'STORE', store), \
                    patch.object(backup, 'BACKUP_ROOT', backup_root), \
                    patch.object(backup.fm, 'scp_download', side_effect=fake_scp_download):
                backup_dir = backup.backup_raw(root, 'field_map', options)
                backup.backup_final(root, 'field_map', options)
            expected_dir = backup_root / ('field_map__' + batch)
            self.assertEqual(backup_dir, expected_dir)
            self.assertEqual((expected_dir / 'raw' / 'field_map.pcd').read_bytes(), PCD)
            self.assertEqual((expected_dir / 'rtk' / 'recorded' / 'odometry.jsonl').read_text(),
                             '{"pose": 1}\n')
            self.assertEqual((expected_dir / 'rtk' / 'recorded' / 'fix.jsonl').read_text(),
                             '{"fix": 1}\n')
            self.assertEqual((expected_dir / 'rtk' / 'meta' / 'metadata.json').read_text(),
                             '{"map_id": "field_map"}')
            self.assertEqual((expected_dir / 'final' / 'map' / 'field_map.pgm').read_bytes(),
                             b'P5\n1 1\n255\n\x00')
            self.assertEqual((expected_dir / 'final' / 'map' / 'field_map.pcd').read_bytes(), PCD)
            self.assertTrue((expected_dir / 'final' / 'rtk' / 'map_georeference.yaml').is_file())
            record = json.loads((expected_dir / 'backup.json').read_text())
            self.assertEqual(record['pcd_sha256'], pcd_sha())
            self.assertTrue(record['final_complete'])
            self.assertEqual(record['rtk_result']['status'], 'VALID')
            self.assertEqual(record['files']['raw/field_map.pcd']['sha256'], pcd_sha())

    def test_save_requests_normal_save_then_resumes_with_rtk(self):
        with tempfile.TemporaryDirectory() as tmp:
            store = Path(tmp) / 'store'
            root = store / 'save_map'
            ticket = 'b' * 32
            batch = 'factory_named_mapping_save_map_20261217_120000_42'
            state = dict(
                name='save_map', robot=ROBOT, ticket=ticket, stage='MAPPING',
                rtk=dict(enabled=True, outdoor_confirmed=True, token=ticket))
            write_manifest(root, 'save_map', state)
            artifact = dict(
                name='save_map', batch=batch,
                path=fm.PROJECT + '/results/' + batch + '/save_map.pcd',
                sha256='0' * 64, bytes=123, points=42)
            remote_calls = []
            run_calls = []

            def fake_remote_json(options, source, *args):
                remote_calls.append(source)
                if source is fm.STOP_CAPTURE:
                    return {'phase': 'stopping'}
                if source is fm.WAIT_CAPTURE:
                    return artifact
                raise AssertionError('unexpected remote call %r' % (source,))

            def fake_run_batch(root_arg, name, options, resume, *, report=None,
                               commands=None, rtk=False, rtk_outdoor=False):
                run_calls.append(dict(root=root_arg, name=name, resume=resume,
                                      rtk=rtk, rtk_outdoor=rtk_outdoor,
                                      has_report=callable(report)))
                return str(Path(root_arg) / 'output' / (name + '.yaml'))

            backup_dir = Path(tmp) / 'backup_result'
            with patch.object(backup, 'STORE', store), \
                    patch.object(backup, 'BACKUP_ROOT', store / '.raw_backups'), \
                    patch.object(backup.fm, 'connection', fake_connection), \
                    patch.object(backup.fm, 'remote_json', side_effect=fake_remote_json), \
                    patch.object(backup.fm, 'run_batch', side_effect=fake_run_batch), \
                    patch.object(backup, 'backup_final_safe', return_value=backup_dir):
                code = backup.cmd_save(argparse.Namespace(
                    name='save_map', robot='', key=''))
            self.assertEqual(code, 0)
            self.assertEqual(remote_calls, [fm.STOP_CAPTURE, fm.WAIT_CAPTURE])
            self.assertEqual(len(run_calls), 1)
            self.assertTrue(run_calls[0]['resume'])
            self.assertTrue(run_calls[0]['rtk'])
            self.assertTrue(run_calls[0]['rtk_outdoor'])
            self.assertTrue(run_calls[0]['has_report'])

    def test_resume_refuses_to_kill_still_capturing_mapping(self):
        with tempfile.TemporaryDirectory() as tmp:
            store = Path(tmp) / 'store'
            root = store / 'active_map'
            ticket = 'd' * 32
            write_manifest(root, 'active_map', dict(
                name='active_map', robot=ROBOT, ticket=ticket, stage='MAPPING',
                rtk=dict(enabled=True, outdoor_confirmed=True, token=ticket)))

            def fake_remote_json(options, source, *args):
                self.assertIs(source, backup.CAPTURE_PHASE)
                return {'phase': 'capturing', 'returncode': None, 'operator_stopped': None}

            called = []
            with patch.object(backup, 'STORE', store), \
                    patch.object(backup, 'BACKUP_ROOT', store / '.raw_backups'), \
                    patch.object(backup.fm, 'connection', fake_connection), \
                    patch.object(backup.fm, 'remote_json', side_effect=fake_remote_json), \
                    patch.object(backup.fm, 'run_batch', side_effect=lambda *a, **k: called.append(a)):
                out, err = io.StringIO(), io.StringIO()
                with redirect_stdout(out), redirect_stderr(err):
                    code = backup.cmd_resume(argparse.Namespace(
                        name='active_map', robot='', key=''))
            self.assertEqual(code, 1)
            self.assertEqual(called, [])
            combined = out.getvalue() + err.getvalue()
            self.assertIn('仍在进行中', combined)
            self.assertIn('save active_map', combined)

    def test_recover_requires_outdoor_sidecar_metadata_for_rtk(self):
        job = dict(tickets=['c' * 32])
        sessions = [dict(token='c' * 32, exists=True, metadata_exists=True,
                         metadata_outdoor_eligible=False, recorded_files={'odometry.jsonl': 1})]
        session, note = backup.select_rtk_session(job, sessions)
        self.assertIsNone(session)
        self.assertIn('未自动恢复 RTK', note)
        sessions[0]['metadata_outdoor_eligible'] = True
        session, note = backup.select_rtk_session(job, sessions)
        self.assertEqual(session['token'], 'c' * 32)
        self.assertIsNone(note)

    def test_recover_rebuilds_batch_and_backs_up_remote_raw(self):
        with tempfile.TemporaryDirectory() as tmp:
            store = Path(tmp) / 'store'
            backup_root = store / '.raw_backups'
            name = 'recover_map'
            ticket = 'c' * 32
            batch = 'factory_named_mapping_recover_map_20261217_120000_77'
            remote_pcd = fm.PROJECT + '/results/' + batch + '/' + name + '.pcd'
            remote_rtk = ('/home/ysc/lite3_patrol_project/rtk_stage1/results/ui_mapping_rtk/'
                          + name + '_' + ticket)
            info = dict(
                name=name,
                jobs=[dict(batch=batch, phase='complete', returncode=0,
                           operator_stopped=True, originals_unchanged=True,
                           pcd_output=remote_pcd, record_sha256=pcd_sha(), points=1,
                           path=remote_pcd, sha256=pcd_sha(), bytes=len(PCD),
                           tickets=[ticket],
                           manifest='/home/ysc/lite3_patrol_project/results/' + batch + '/manifest.json')],
                rtk_sessions=[dict(
                    token=ticket, name=name, out_dir=remote_rtk,
                    state_file='/home/ysc/lite3_patrol_project/rtk_stage1/results/state/'
                               + 'ui_sidecar_' + ticket + '.json',
                    exists=True, metadata_exists=True,
                    metadata_outdoor_eligible=True,
                    stop_result_exists=True,
                    recorded_files={'odometry.jsonl': 12}, bag_exists=True,
                    state_active=False)])
            scp_calls = []
            run_calls = []

            def fake_scp_download(link, remote_path, local_path, recursive=False, check=True):
                remote_path = str(remote_path)
                local_path = Path(local_path)
                scp_calls.append(remote_path)
                if remote_path == remote_pcd:
                    local_path.parent.mkdir(parents=True, exist_ok=True)
                    local_path.write_bytes(PCD)
                    return subprocess.CompletedProcess([], 0, '', '')
                if remote_path.endswith('/recorded'):
                    local_path.mkdir(parents=True)
                    (local_path / 'odometry.jsonl').write_text('{"odometry": 1}\n')
                    return subprocess.CompletedProcess([], 0, '', '')
                if remote_path.endswith('/manifest.json'):
                    local_path.parent.mkdir(parents=True, exist_ok=True)
                    local_path.write_text(json.dumps(dict(
                        name=name, operation='mapping', phase='complete')))
                    return subprocess.CompletedProcess([], 0, '', '')
                if remote_path.endswith('/metadata.json'):
                    local_path.parent.mkdir(parents=True, exist_ok=True)
                    local_path.write_text('{"map_id": "recover_map"}')
                    return subprocess.CompletedProcess([], 0, '', '')
                return subprocess.CompletedProcess([], 1, '', 'missing')

            def fake_run_batch(root_arg, name_arg, options, resume, *, report=None,
                               commands=None, rtk=False, rtk_outdoor=False):
                root_arg = Path(root_arg)
                state = json.loads((root_arg / 'manifest.json').read_text())
                run_calls.append(dict(
                    root=root_arg, name=name_arg, resume=resume,
                    rtk=rtk, rtk_outdoor=rtk_outdoor,
                    artifact=state.get('artifact'), rtk_state=state.get('rtk')))
                (root_arg / 'output').mkdir(exist_ok=True)
                (root_arg / 'output' / (name_arg + '.pgm')).write_bytes(
                    b'P5\n1 1\n255\n\x00')
                (root_arg / 'output' / (name_arg + '.yaml')).write_text(
                    'image: %s.pgm\nresolution: 0.05\norigin: [0, 0, 0]\n' % name_arg)
                return str(root_arg / 'output' / (name_arg + '.yaml'))

            def fake_remote_json(options, source, *args):
                self.assertIs(source, backup.REMOTE_RECOVER_INFO)
                return info

            with patch.object(backup, 'STORE', store), \
                    patch.object(backup, 'BACKUP_ROOT', backup_root), \
                    patch.object(backup.fm, 'connection', fake_connection), \
                    patch.object(backup.fm, 'remote_json', side_effect=fake_remote_json), \
                    patch.object(backup.fm, 'scp_download', side_effect=fake_scp_download), \
                    patch.object(backup.fm, 'run_batch', side_effect=fake_run_batch):
                out = io.StringIO()
                with redirect_stdout(out):
                    code = backup.cmd_recover(argparse.Namespace(
                        name=name, batch='', latest=False, robot=ROBOT, key=''))
            self.assertEqual(code, 0, out.getvalue())
            self.assertIn('RAW_BACKUP=', out.getvalue())
            backup_dir = backup_root / (name + '__' + batch)
            self.assertEqual((backup_dir / 'raw' / (name + '.pcd')).read_bytes(), PCD)
            self.assertEqual(
                (backup_dir / 'rtk' / 'recorded' / 'odometry.jsonl').read_text(),
                '{"odometry": 1}\n')
            record = json.loads((backup_dir / 'backup.json').read_text())
            self.assertTrue(record['recovered_from_remote'])
            self.assertEqual(record['pcd_sha256'], pcd_sha())
            self.assertEqual(record['remote_job_path'], remote_pcd)
            self.assertEqual(record['remote_rtk_dir'], remote_rtk)
            self.assertEqual(len(run_calls), 1)
            call = run_calls[0]
            self.assertTrue(call['resume'])
            self.assertTrue(call['rtk'])
            self.assertTrue(call['rtk_outdoor'])
            self.assertEqual(call['artifact']['batch'], batch)
            self.assertEqual(call['artifact']['path'], remote_pcd)
            self.assertEqual(call['rtk_state']['token'], ticket)
            self.assertEqual(call['rtk_state']['remote_dir'], remote_rtk)
            root = store / name
            self.assertEqual((root / 'input' / (name + '.pcd')).read_bytes(), PCD)
            self.assertTrue((root / 'manifest.json').is_file())
            self.assertTrue((backup_dir / 'final' / 'map' / (name + '.yaml')).is_file())

    def test_recover_refuses_to_overwrite_existing_directory_without_manifest(self):
        with tempfile.TemporaryDirectory() as tmp:
            store = Path(tmp) / 'store'
            backup_root = store / '.raw_backups'
            name = 'existing_map'
            batch = 'factory_named_mapping_existing_map_20261217_120000_88'
            remote_pcd = fm.PROJECT + '/results/' + batch + '/' + name + '.pcd'
            root = store / name
            root.mkdir(parents=True)
            (root / 'keep.txt').write_text('do not delete')
            info = dict(
                name=name,
                jobs=[dict(batch=batch, phase='complete', returncode=0,
                           operator_stopped=True, originals_unchanged=True,
                           pcd_output=remote_pcd, record_sha256=pcd_sha(), points=1,
                           path=remote_pcd, sha256=pcd_sha(), bytes=len(PCD),
                           tickets=[],
                           manifest='/home/ysc/lite3_patrol_project/results/' + batch + '/manifest.json')],
                rtk_sessions=[])

            def fake_scp_download(link, remote_path, local_path, recursive=False, check=True):
                local_path = Path(local_path)
                if str(remote_path) == remote_pcd:
                    local_path.parent.mkdir(parents=True, exist_ok=True)
                    local_path.write_bytes(PCD)
                    return subprocess.CompletedProcess([], 0, '', '')
                if str(remote_path).endswith('/manifest.json'):
                    local_path.parent.mkdir(parents=True, exist_ok=True)
                    local_path.write_text('{}')
                    return subprocess.CompletedProcess([], 0, '', '')
                return subprocess.CompletedProcess([], 1, '', 'missing')

            with patch.object(backup, 'STORE', store), \
                    patch.object(backup, 'BACKUP_ROOT', backup_root), \
                    patch.object(backup.fm, 'connection', fake_connection), \
                    patch.object(backup.fm, 'remote_json', return_value=info), \
                    patch.object(backup.fm, 'scp_download', side_effect=fake_scp_download), \
                    patch.object(backup.fm, 'run_batch', side_effect=AssertionError('must not run')):
                err = io.StringIO()
                with redirect_stderr(err):
                    code = backup.cmd_recover(argparse.Namespace(
                        name=name, batch='', latest=False, robot=ROBOT, key=''))
            self.assertEqual(code, 1)
            self.assertIn('未覆盖', err.getvalue())
            self.assertEqual((root / 'keep.txt').read_text(), 'do not delete')
            self.assertFalse((root / 'manifest.json').exists())
            self.assertTrue((backup_root / (name + '__' + batch) / 'raw' /
                             (name + '.pcd')).is_file())


if __name__ == '__main__':
    unittest.main()
