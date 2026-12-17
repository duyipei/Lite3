"""Only local files and mocks. Never connect to a robot."""
import hashlib
import json
from pathlib import Path
import os
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch
from scripts import factory_mapping as cli

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'backend'))
import factory_isolated_mapping as iso


class FactoryTerminal(unittest.TestCase):
    def test_ui_save_requests_stop_once_and_waits_for_native_exit(self):
        program = """
from pathlib import Path
import sys, time
print('[INFO] [run_mapping_online-1]: process started with pid [42]', flush=True)
print('IMU Initial Done', flush=True)
print('[ mapping ]: In num: 10', flush=True)
deadline = time.monotonic() + 5
while not Path(sys.argv[1]).is_file():
    assert time.monotonic() < deadline
    time.sleep(.02)
print('finish done', flush=True)
"""
        with tempfile.TemporaryDirectory() as directory:
            log = Path(directory) / 'capture.log'
            stop = Path(directory) / 'save.request'
            flags = []
            stages = []
            stops = []

            class Link:
                env = os.environ.copy()

                def command(self, argv, terminal):
                    flags.append(terminal)
                    return [sys.executable, '-B', '-c', program, str(stop)]

            read_fd, write_fd = os.pipe()
            with os.fdopen(read_fd, 'rb') as commands, os.fdopen(write_fd, 'wb') as control:
                def report(stage, _):
                    stages.append(stage)
                    if stage == 'SCANNING':
                        control.write(b'stop\nstop\n')
                        control.flush()

                def request_save():
                    stops.append(True)
                    stop.touch()

                cli.ui_capture(Link(), [], log, report, commands, request_save)
            self.assertEqual(flags, [True])
            self.assertEqual(stops, [True])
            self.assertEqual(stages, ['CAPTURING', 'SCANNING', 'SAVING'])
            self.assertIn('finish done', log.read_text())

    def test_lookup_accepts_only_the_finished_job_with_the_launch_pid(self):
        with tempfile.TemporaryDirectory() as directory:
            project = Path(directory)
            results = project / 'results'
            results.mkdir()
            name = 'test_scan'
            token = 'f' * 32
            ticket = results / ('.factory_mapping_' + token + '.pid')
            ticket.write_text('42\n')
            for pid, phase in ((42, 'complete'), (43, 'capturing')):
                job = results / ('factory_named_mapping_test_scan_20261216_120000_' + str(pid))
                job.mkdir()
                pcd = job / (name + '.pcd')
                pcd.write_bytes(b'fixture PCD')
                (job / 'manifest.json').write_text(json.dumps(dict(
                    name=name, operation='mapping', phase=phase,
                    originals_unchanged=True, operator_stopped=True, pcd_output=str(pcd),
                    pcd_sha256=hashlib.sha256(pcd.read_bytes()).hexdigest(), points=45,
                )))

            def lookup():
                return subprocess.run([sys.executable, '-B', '-c', cli.READ_CAPTURE,
                                       str(project), name, token], text=True, capture_output=True)

            result = lookup()
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertTrue(json.loads(result.stdout)['batch'].endswith('_42'))
            ticket.write_text('43\n')
            earlier = min(p.stat().st_mtime_ns for p in results.glob('factory_named_mapping_*'))
            os.utime(ticket, ns=(earlier, earlier))
            result = lookup()
            self.assertNotEqual(result.returncode, 0)
            self.assertIn('尚未正常保存', result.stderr)

    def test_terminal_launch_records_the_same_pid_used_by_the_factory_entry(self):
        with tempfile.TemporaryDirectory() as directory:
            project = Path(directory)
            (project / 'results').mkdir()
            (project / 'navigation').mkdir()
            entry = project / 'navigation/start_factory_mapping_named.sh'
            entry.write_text('printf "%s %s\\n" "$$" "$1"\n')
            name = 'test_scan'
            token = 'e' * 32
            args = ['bash', '-c', cli.START_MAPPING, 'factory-mapping', str(project), name, token]
            result = subprocess.run(args, check=True, text=True, capture_output=True)
            ticket = project / 'results' / ('.factory_mapping_' + token + '.pid')
            self.assertIn(ticket.read_text().strip() + ' ' + name, result.stdout)
            self.assertNotEqual(subprocess.run(args, capture_output=True).returncode, 0)

    def test_native_launch_backup_finish_and_hash(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            job=root/'results'/'job'
            (job/'mapping').mkdir(parents=True)
            (job/'inputs.ready').touch()
            maps=root/'system/map'
            maps.mkdir(parents=True)
            src=maps/'lite3.pcd'
            src.write_bytes(b'original')
            def simulate(cmd,directory,cwd):
                self.assertEqual(cmd,['ros2','launch','faster_lio','mapping_c16.launch.py'])
                self.assertFalse(src.exists())
                self.assertEqual(cwd,root)
                src.write_bytes(b'FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nWIDTH 1\nHEIGHT 1\nPOINTS 1\nDATA binary\n'+bytes(12))
                (job/'mapping.log').write_text(''.join('[run_mapping_online-1] '+line+'\n' for line in
                   ('finishing mapping','current scan saved to '+str(src),'finish done','process has finished cleanly')))
                return 0,True
            with patch.object(Path,'home',return_value=root),patch.object(iso.flow,'ROOT',root),\
                    patch.object(iso.diag,'confirm_current') as confirm,patch.object(iso,'wait_driver'),\
                    patch.object(iso,'factory_inputs',return_value={}),patch.object(iso,'run_isolated',simulate),\
                    patch.object(iso.named,'require_idle'),patch.object(iso,'check_conflicts'):
                result=iso.run_capture(root,root,'day_1',job,{},native_launch=True)
            confirm.assert_called_once_with(job/'mapping')
            self.assertEqual(result['phase'],'pcd_saved')
            self.assertEqual(result['sha256'],iso.named.sha256(src))
            self.assertEqual(Path(result['archive']).read_bytes(),src.read_bytes())
            self.assertEqual(Path(result['backup']).read_bytes(),b'original')

    def test_jetson_map_resolution_supports_published_and_legacy_layouts(self):
        with tempfile.TemporaryDirectory() as tmp:
            factory=Path(tmp)
            maps=factory/'system/map'
            published=maps/'scan'
            published.mkdir(parents=True)
            (published/'scan.pcd').write_bytes(
                b'FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nWIDTH 1\nHEIGHT 1\nPOINTS 1\nDATA binary\n'+bytes(12))
            (published/'scan.pgm').write_bytes(b'P5\n1 1\n255\n\x00')
            (published/'scan.yaml').write_text('image: scan.pgm\nresolution: 0.05\norigin: [0, 0, 0]\n')
            self.assertEqual(iso.named.validate_named_files(factory,'scan')['pcd'],published/'scan.pcd')
            (maps/'scan.pcd').touch()
            self.assertEqual(iso.named.map_file_paths(factory,'scan')['yaml'],maps/'scan.yaml')
