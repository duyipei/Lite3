"""Offline tests for RTK-assisted mapping integration in the UI mapping flow."""
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import time
from types import SimpleNamespace
import yaml
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[2]
PKG = ROOT / 'rtk_stage1_ws' / 'src' / 'rtk_stage1'
if str(PKG) not in sys.path:
    sys.path.insert(0, str(PKG))
sys.path.insert(0, str(ROOT))

from scripts import factory_mapping as cli
from rtk_stage1 import extrinsics as ext_mod
from rtk_stage1 import simulation
from rtk_stage1.time_sync import format_iso_utc


def _write_synthetic_recording(directory):
    """Create recorder JSONL files from the SIMULATION_ONLY trajectory matching local extrinsics."""
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    local = yaml.safe_load((ROOT / 'rtk_stage1/config/gnss_extrinsics.yaml').read_text())
    sim_doc = {
        'schema_version': 'rtk-stage1/extrinsics/1', 'status': 'SIMULATION_ONLY',
        'simulation_only': True,
        'primary_antenna': {'translation_m': local['primary_antenna']['translation_m'],
                            'uncertainty_m': [0.01, 0.01, 0.01], 'confirmed': False},
        'lio_body_to_base_link': {'translation_m': [0.0, 0.0, 0.0],
                                  'rotation_xyzw': [0.0, 0.0, 0.0, 1.0], 'confirmed': False},
        'dual_antenna': {'antenna1_to_antenna2_baseline_m': 0.08,
                         'baseline_yaw_offset_deg': 0.0, 'confirmed': False},
    }
    data = simulation.build_simulation_data(sim_doc)
    with (directory / 'odometry.jsonl').open('w') as f:
        for s in data['lio_samples']:
            f.write(json.dumps(dict(
                data_source='REAL_MAPPING_SESSION', georeference_eligible=True,
                receive_epoch_s=s['receive_epoch_s'],
                receive_time_utc=format_iso_utc(s['receive_epoch_s']),
                header_stamp_s=s['header_stamp_s'], frame_id='camera_init',
                child_frame_id='body', pose=dict(position=s['position'],
                                                 orientation=s['orientation']))) + '\n')
    with (directory / 'fix.jsonl').open('w') as ff, \
            (directory / 'status.jsonl').open('w') as sf, \
            (directory / 'heading.jsonl').open('w') as hf, \
            (directory / 'time_reference.jsonl').open('w') as tf:
        for s in data['gnss_samples']:
            te = s['gnss_time_epoch']
            valid = s['position_valid']
            st = 2 if s['fix_type'] in ('RTK_FIXED', 'RTK_FLOAT') else (0 if s['fix_type'] == 'SINGLE' else -1)
            ff.write(json.dumps(dict(
                data_source='REAL_MAPPING_SESSION', receive_epoch_s=s['receive_epoch_s'],
                receive_time_utc=format_iso_utc(s['receive_epoch_s']),
                header_stamp_s=te, frame_id='wgs84', status=st, service=s['fix_type'],
                latitude_deg=s['latitude_deg'] if valid else float('nan'),
                longitude_deg=s['longitude_deg'] if valid else float('nan'),
                ellipsoid_height_m=s['ellipsoid_height_m'] if valid else float('nan'),
                position_covariance=[0.001, 0, 0, 0, 0.001, 0, 0, 0, 0.002] if valid else [0.0] * 9,
                position_covariance_type=2 if valid else 0)) + '\n')
            sf.write(json.dumps(dict(
                data_source='REAL_MAPPING_SESSION', receive_epoch_s=s['receive_epoch_s'],
                receive_time_utc=format_iso_utc(s['receive_epoch_s']),
                data=dict(fix_type=s['fix_type'], gga_quality=s['gga_quality'],
                          position_valid=valid, diff_age_s=s['diff_age_s'], hdop=s['hdop'],
                          satellites_used=20, gnss_time=s['gnss_time'],
                          data_source='REAL_MAPPING_SESSION', georeference_eligible=True))) + '\n')
            hf.write(json.dumps(dict(
                data_source='REAL_MAPPING_SESSION', receive_epoch_s=s['receive_epoch_s'],
                data=dict(valid=True, heading_deg=259.6, heading_std_deg=18.6,
                          baseline_length_m=0.085, solution_status='SOL_COMPUTED',
                          solution_type='NARROW_INT'))) + '\n')
            tf.write(json.dumps(dict(
                data_source='REAL_MAPPING_SESSION', receive_epoch_s=s['receive_epoch_s'],
                data=dict(gnss_time=s['gnss_time'], gnss_time_valid=True))) + '\n')
    return data


class RTKMappingScriptTests(unittest.TestCase):
    def test_rtk_mapping_requires_explicit_outdoor_confirmation(self):
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaisesRegex(ValueError, '仅限室外'):
                cli.run_batch(Path(tmp), 'x', None, False, rtk=True, rtk_outdoor=False)
        for args in (['--rtk'],):
            env = dict(os.environ)
            result = subprocess.run(
                [sys.executable, str(ROOT / 'scripts/factory_mapping.py'), '--ui-worker',
                 '--robot', 'fixture@offline', '--key', '', *args, 'lock_test'],
                cwd=ROOT, env=env, capture_output=True, text=True, timeout=30)
            self.assertNotEqual(result.returncode, 0)
            self.assertIn('仅限室外', result.stderr)

    def test_finalize_rtk_ui_builds_georef_and_uploads_package(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / 'batch'
            (root / 'input').mkdir(parents=True)
            (root / 'output').mkdir(parents=True)
            name = 'rtk_field_test'
            pcd = root / 'input' / (name + '.pcd')
            pcd.write_bytes(b'UI mapping fixture PCD bytes')
            (root / 'output' / (name + '.pgm')).write_bytes(b'P5\n1 1\n255\n\x00')
            (root / 'output' / (name + '.yaml')).write_text(
                'image: %s.pgm\nresolution: 0.05\norigin: [0, 0, 0]\n' % name)
            fixture = Path(tmp) / 'remote_recorded'
            _write_synthetic_recording(fixture)
            remote_dir = '/remote/ui_rtk'
            state = dict(name=name, batch='factory_console_mapping_TEST', ticket='a' * 32,
                         rtk=dict(enabled=True, token='a' * 32, remote_dir=remote_dir,
                                  stop=dict(counts={'odometry': 1801, 'fix': 181},
                                            bag=dict(dir='/remote/ui_rtk/bag'))))
            options = SimpleNamespace(robot='fixture@offline', options=[], env=os.environ.copy())
            reports = []

            def fake_scp_download(link, remote_path, local_path, recursive=False, check=True):
                local_path = Path(local_path)
                if str(remote_path).endswith('/recorded'):
                    shutil.copytree(fixture, local_path / 'recorded')
                elif str(remote_path).endswith('stop_result.json'):
                    local_path.parent.mkdir(parents=True, exist_ok=True)
                    local_path.write_text(json.dumps(state['rtk']['stop']))
                elif str(remote_path).endswith('metadata.json'):
                    local_path.parent.mkdir(parents=True, exist_ok=True)
                    local_path.write_text('{}')
                return subprocess.CompletedProcess([], 0, '', '')

            real_run = cli.subprocess.run

            def fake_run(cmd, *args, **kwargs):
                if cmd and cmd[0] == 'scp':
                    return subprocess.CompletedProcess(cmd, 0, '', '')
                return real_run(cmd, *args, **kwargs)

            with patch.object(cli, 'scp_download', side_effect=fake_scp_download), \
                    patch.object(cli, 'ssh', return_value=subprocess.CompletedProcess([], 0, '', '')), \
                    patch.object(cli, 'remote_json', side_effect=lambda opt, src, base, expected: json.loads(expected)), \
                    patch.object(cli.subprocess, 'run', side_effect=fake_run):
                result = cli.finalize_rtk_ui(root, name, options, state,
                                             lambda stage, detail: reports.append((stage, detail)))
            self.assertTrue(result['ok'], result)
            self.assertEqual(result['status'], 'VALID')
            self.assertEqual(result['data_source'], 'REAL_MAPPING_SESSION')
            self.assertTrue(result['outdoor_session'])
            self.assertTrue(result['assumptions'])
            self.assertIn('extrinsics_confirmed_false', result['assumptions'])
            georef_path = Path(result['georef'])
            self.assertTrue(georef_path.is_file())
            import yaml
            doc = yaml.safe_load(georef_path.read_text())
            self.assertEqual(doc['status'], 'VALID')
            self.assertEqual(doc['pcd']['path'], 'lite3.pcd')
            self.assertEqual((doc.get('extrinsics') or {}).get('assumed_zero'), True)
            self.assertIn('RTK_GEOREF', [stage for stage, _ in reports])
            self.assertIn('RTK_COMPLETED', [stage for stage, _ in reports])
            pkg = root / 'rtk' / 'map_package'
            self.assertTrue((pkg / 'map_georeference.yaml').is_file())
            self.assertTrue((pkg / 'lite3.pcd').is_file())
            self.assertEqual((pkg / 'lite3.pcd').read_bytes(), pcd.read_bytes())
            sync = json.loads((root / 'rtk' / 'rtk_sync_result.json').read_text())
            self.assertIn('lite3.pcd', sync['files'])
            self.assertTrue(result['remote_map_dir'].endswith('/rtk_stage1/maps/' + name))


class RTKMappingUITests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
        from PyQt5.QtWidgets import QApplication
        cls.app = QApplication.instance() or QApplication([])

    def _window(self):
        from ui.window import ConsoleWindow
        window = ConsoleWindow()
        window.timer.stop()
        self.addCleanup(window.close)
        window.session.command = Mock()
        window.session.connected = True
        window.session.seen = window.session.clock()
        window.session.state = {'navigation_runtime': {'idle': True}}
        window.map_endpoint = ('fixture@offline', '/fixture/custom-key')
        return window

    def test_rtk_confirmation_required_and_passed_to_process(self):
        window = self._window()
        with tempfile.TemporaryDirectory() as directory, patch('ui.window.STORE', Path(directory)), \
                patch.object(window.mapping_process, 'start') as launch:
            window.mapping_name.setText('outdoor_rtk_test')
            window.mapping_confirm.setChecked(True)
            window.mapping_rtk.setChecked(True)
            window.refresh()
            self.assertFalse(window.mapping_start.isEnabled())
            launch.assert_not_called()
            window.mapping_rtk_confirm.setChecked(True)
            window.refresh()
            self.assertTrue(window.mapping_start.isEnabled())
            window.start_mapping()
            launch.assert_called_once_with('outdoor_rtk_test', 'fixture@offline',
                                           '/fixture/custom-key', resume=False,
                                           rtk=True, rtk_outdoor=True)
            self.assertFalse(window.mapping_confirm.isChecked())
            self.assertFalse(window.mapping_rtk_confirm.isChecked())

    def test_default_mapping_call_unchanged_without_rtk(self):
        window = self._window()
        with tempfile.TemporaryDirectory() as directory, patch('ui.window.STORE', Path(directory)), \
                patch.object(window.mapping_process, 'start') as launch:
            window.mapping_name.setText('plain_map')
            window.mapping_confirm.setChecked(True)
            window.start_mapping()
            launch.assert_called_once_with('plain_map', 'fixture@offline',
                                           '/fixture/custom-key', resume=False)

    def test_rtk_progress_updates_rtk_status_label(self):
        window = self._window()
        window.mapping_rtk_status.setText('RTK 辅助建图未启用（仅原厂建图）')
        window.map_progress('RTK_RECORDING', '室外 RTK 辅助建图已启动')
        self.assertIn('RTK', window.mapping_rtk_status.text())
        window.map_progress('RTK_STATUS', 'RTK 状态：RTK_FIXED · 卫星 23 · 差分 1.0 s · 轨迹 10 条 / RTK 2 条')
        self.assertIn('RTK_FIXED', window.mapping_rtk_status.text())
        window.map_progress('RTK_GEOREF', '状态 VALID · 匹配 144 样本 · RMSE 0.066 m')
        self.assertIn('状态 VALID', window.mapping_rtk_status.text())
        self.assertIn('RTK_GEOREF', window.mapping_details.toPlainText())

    def test_mapping_process_passes_rtk_flags_and_guards_outdoor(self):
        from ui.mapping_process import FactoryMappingProcess
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / 'scripts').mkdir()
            (root / 'scripts/factory_mapping.py').write_text(
                'import json,sys\n'
                'assert sys.argv[1:] == ["--ui-worker","--robot","fixture@offline","--key","",'
                '"--rtk","--rtk-outdoor","fixture"]\n'
                'print("LITE3_MAPPING_EVENT "+json.dumps(dict(stage="COMPLETED",detail="/x.yaml")), flush=True)\n')
            worker = FactoryMappingProcess()
            with self.assertRaisesRegex(ValueError, '仅限室外'):
                worker.start('fixture', 'fixture@offline', '', rtk=True, rtk_outdoor=False)
            results, failures = [], []
            worker.completed.connect(results.append)
            worker.failed.connect(failures.append)
            with patch('ui.mapping_process.ROOT', root):
                worker.start('fixture', 'fixture@offline', '', rtk=True, rtk_outdoor=True)
                deadline = time.monotonic() + 5
                while worker.active and time.monotonic() < deadline:
                    self.app.processEvents()
                    time.sleep(.01)
            self.assertEqual(failures, [])
            self.assertEqual(results, ['/x.yaml'])


if __name__ == '__main__':
    unittest.main()
