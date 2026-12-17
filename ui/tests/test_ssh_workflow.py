"""No network or ROS. Validate fail-closed boundaries, retries and directory publication."""
import json
import tempfile
from pathlib import Path
import unittest
from unittest.mock import patch, Mock
from ui import map_workflow as w
from ui.map_publish import publish


class Workflow(unittest.TestCase):
    def setUp(self):
        temp=tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root=Path(temp.name)
        self.job=self.root/'maps/field'
        self.remote=self.root/'remote'
        self.remote.mkdir()
        self.data=b'FIELDS x y z\nTYPE F F F\nSIZE 4 4 4\nWIDTH 1\nHEIGHT 1\nPOINTS 1\nDATA binary\n'+bytes(12)
        self.raw=self.remote/'lite3.pcd'
        self.raw.write_bytes(self.data)
        batch='factory_console_mapping_unit'
        self.a=dict(name='field',phase='pcd_saved',batch=batch,job=str(w.JOBS/batch),path=str(w.SOURCE),
                    bytes=len(self.data),points=1,sha256=w.digest(self.raw),returncode=0,operator_stopped=True,
                    finish_verified=True,source_current=True)

        def transfer(ssh,env,src,dst,log,*args):
            if str(src).endswith('pcd'):
                self.assertEqual(src,'fixture@offline:'+str(w.SOURCE))
                self.assertEqual(dst.suffix,'.part')
                dst.write_bytes(self.data)
            else:
                dst.write_text('test')

        self.scp=Mock(side_effect=transfer)
        self.vm=Mock(side_effect=self.fixture)
        self.send=Mock(return_value={'path':'fixture'})
        settings=patch.multiple(w,STORE=self.root/'maps',ROOT=self.root,scp=self.scp,
            credentials=lambda k:([],{}),vm=self.vm,publish=self.send)
        settings.start()
        self.addCleanup(settings.stop)

    def fixture(self,root,a,stage):
        val=root/'validation'
        if stage=='convert':
            (root/'output/field.pgm').write_bytes(b'P5\n1 1\n255\n'+bytes([128]))
            (root/'output/field.yaml').write_text('image: field.pgm')
            (val/'before.i8').write_bytes(bytes([255]))
            grid=dict(width=1,height=1,resolution=.05,xyz=[0,0,0],counts={'0':0,'100':0,'-1':1},
                      sha256=w.digest(val/'before.i8'))
            files=w.triplet(root,a)
            w.atomic_json(val/'conversion_hashes.json',files)
            w.atomic_json(val/'conversion_result.json',dict(name=a['name'],batch=a['batch'],points=1,
                grid=grid,files=files,seconds=1))
        else:
            record=w.evidence(root,a)
            (val/'after.i8').write_bytes(bytes([255]))
            w.atomic_json(val/'grid_validation.json',dict(batch=a['batch'],files=record['files'],
                after=record['grid'],ok=True,different_cells=0))

    def finish(self):
        return w.finish_map(self.a,'fixture@offline')

    def test_missing_finish(self):
        for values in [dict(phase='failed'),dict(operator_stopped=False),dict(returncode=1),
                       dict(active=True),dict(finish_verified=False),dict(job='/other'),dict(path='/old.pcd')]:
            with self.assertRaises(ValueError):
                w.finish_map(dict(self.a,**values),'fixture@offline')
        self.scp.assert_not_called()

    def test_changed_remote(self):
        self.a['source_current']=False
        with self.assertRaisesRegex(RuntimeError,'PCD_DOWNLOAD_FAILED'):
            self.finish()
        self.scp.assert_not_called()

    def test_interrupted_download(self):
        once=self.scp.side_effect
        self.scp.side_effect=TimeoutError('interrupted')
        with self.assertRaisesRegex(RuntimeError,'PCD_DOWNLOAD_FAILED'):
            self.finish()
        self.vm.assert_not_called()
        self.scp.side_effect=once
        self.finish()
        self.assertTrue(w.read(self.job/'input/pcd_hash.json')['verified'])

    def test_bad_digest(self):
        self.a['sha256']='0'*64
        with self.assertRaisesRegex(RuntimeError,'PCD_HASH_FAILED'):
            self.finish()
        self.assertFalse((self.job/'input/field.pcd').exists())
        self.vm.assert_not_called()

    def test_truncated_or_extra(self):
        for bad in [self.data[:-1],self.data+b'x',self.data.replace(b'WIDTH 1',b'WIDTH 2')]:
            self.raw.write_bytes(bad)
            with self.assertRaises(ValueError):
                w.validate_pcd(self.raw,strict=True)

    def test_failed_conversion_reuses_input(self):
        self.vm.side_effect=ValueError('converter failed')
        with self.assertRaisesRegex(RuntimeError,'CONVERSION_FAILED'):
            self.finish()
        self.scp.reset_mock()
        self.vm.side_effect=self.fixture
        self.finish()
        self.scp.assert_not_called()

    def test_failed_verify_reuses_map(self):
        def fail(root,a,stage):
            if stage=='verify':
                raise ValueError('readback failed')
            self.fixture(root,a,stage)
        self.vm.side_effect=fail
        with self.assertRaisesRegex(RuntimeError,'MAP_VALIDATION_FAILED'):
            self.finish()
        self.send.assert_not_called()
        self.vm.side_effect=self.fixture
        self.finish()
        self.assertEqual([x.args[-1] for x in self.vm.call_args_list],['convert','verify','verify'])

    def test_nonzero_differences_block(self):
        def mismatch(root,a,stage):
            self.fixture(root,a,stage)
            if stage=='verify':
                p=root/'validation/grid_validation.json'
                w.atomic_json(p,dict(w.read(p),ok=False,different_cells=1))
        self.vm.side_effect=mismatch
        with self.assertRaisesRegex(RuntimeError,'差异格数 1'):
            self.finish()
        self.send.assert_not_called()

    def test_failed_sync_only_retries_sync(self):
        self.send.side_effect=TimeoutError()
        with self.assertRaisesRegex(RuntimeError,'SYNC_FAILED'):
            self.finish()
        self.send.side_effect=None
        self.finish()
        self.assertEqual(self.vm.call_count,2)
        self.assertEqual(self.send.call_count,2)

    def test_no_duplicate_processing(self):
        self.finish()
        self.finish()
        self.assertEqual(self.vm.call_count,2)
        self.assertEqual(w.read(self.job/'manifest.json')['stage'],'COMPLETED')

    def test_no_wrong_batch(self):
        self.finish()
        self.a['batch']+='2'
        self.a['job']+='2'
        with self.assertRaises(ValueError):
            self.finish()

    def test_no_history_overwrite(self):
        self.job.mkdir(parents=True)
        with self.assertRaises(FileExistsError):
            self.finish()
        self.scp.assert_not_called()

    def test_output_changed_blocks_sync(self):
        self.finish()
        self.send.reset_mock()
        (self.job/'output/field.yaml').write_text('image: old.pgm')
        with self.assertRaises(RuntimeError):
            self.finish()
        self.send.assert_not_called()

    def test_stage_commit_and_resume(self):
        files=self.finish()['files']
        request=dict(name='field',batch=self.a['batch'],files=files)
        request.update(publish(self.remote,'prepare',request))
        stage=self.remote/request['stage']
        for filename in files:
            with self.assertRaises(ValueError):
                publish(self.remote,'commit',request)
            self.assertFalse((self.remote/'field').exists())
            src=self.job/('input' if filename.endswith('pcd') else 'output')/filename
            (stage/filename).write_bytes(src.read_bytes())
        receipt=publish(self.remote,'commit',request)
        self.assertEqual(publish(self.remote,'inspect',request),receipt)
        self.assertEqual(publish(self.remote,'prepare',request),receipt)
        self.assertEqual(self.raw.read_bytes(),self.data)
        (self.remote/'field/field.pcd').write_bytes(bytes(len(self.data)))
        with self.assertRaisesRegex(ValueError,'hash'):
            publish(self.remote,'prepare',request)

    def test_forbid_default_and_traversal(self):
        for name in ('lite3','../x','field/y'):
            with self.assertRaises(ValueError):
                publish(self.remote,'prepare',dict(name=name,batch=self.a['batch'],files={}))

    def test_no_replace_empty_dir(self):
        self.finish()
        (self.remote/'field').mkdir()
        with self.assertRaises(ValueError):
            publish(self.remote,'prepare',dict(name='field',batch=self.a['batch'],files=w.triplet(self.job,self.a)))


class QtStageTests(unittest.TestCase):
    def test_script_process_starts_saves_and_reports_result(self):
        import time
        from PyQt5.QtWidgets import QApplication
        from ui.mapping_process import FactoryMappingProcess
        self.app = app = QApplication.instance() or QApplication([])
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / 'scripts').mkdir()
            (root / 'scripts/factory_mapping.py').write_text(r"""import json, sys

def event(stage, detail):
    print('LITE3_MAPPING_EVENT ' + json.dumps(dict(stage=stage, detail=detail)), flush=True)
assert sys.argv[1:] == ['--ui-worker', '--robot', 'fixture@offline', '--key', '', 'fixture']
event('CAPTURING', 'waiting for first frame')
event('SCANNING', 'ready')
assert sys.stdin.readline() == 'stop\n'
event('PCD_SAVED', 'factory captured')
event('MAP_VALIDATING', 'round trip')
event('COMPLETED', '/fixture/output/fixture.yaml')
""")
            worker = FactoryMappingProcess()
            stages, results, failures = [], [], []
            worker.progress.connect(lambda stage, detail: stages.append(stage))
            worker.completed.connect(results.append)
            worker.failed.connect(failures.append)
            with patch('ui.mapping_process.ROOT', root):
                worker.start('fixture', 'fixture@offline', '')
                deadline = time.monotonic() + 5
                while worker.active and worker.stage != 'SCANNING' and time.monotonic() < deadline:
                    app.processEvents()
                    time.sleep(.01)
                self.assertTrue(worker.can_save, failures)
                worker.save()
                self.assertFalse(worker.can_save)
                while worker.active and time.monotonic() < deadline:
                    app.processEvents()
                    time.sleep(.01)
            self.assertEqual(failures, [])
            self.assertEqual(stages, ['CAPTURING','SCANNING','SAVING','PCD_SAVED','MAP_VALIDATING'])
            self.assertEqual(results, ['/fixture/output/fixture.yaml'])

    def test_ui_can_resume_saved_script_batch_without_starting_again(self):
        from PyQt5.QtWidgets import QApplication
        from ui.window import ConsoleWindow
        self.app = QApplication.instance() or QApplication([])
        window = ConsoleWindow()
        window.timer.stop()
        self.addCleanup(window.close)
        window.session.connected = True
        window.session.seen = window.session.clock()
        window.session.state = {'navigation_runtime': {'idle': True}}
        window.map_endpoint = ('fixture@offline', '')
        with tempfile.TemporaryDirectory() as directory:
            store = Path(directory)
            batch = store / 'fixture'
            batch.mkdir()
            (batch / 'manifest.json').write_text(json.dumps(dict(name='fixture',stage='PCD_SAVED',ticket='2'*32)))
            window.mapping_name.setText('fixture')
            with patch('ui.window.STORE', store), patch.object(window.mapping_process, 'start') as launch:
                window.resume_mapping()
            launch.assert_called_once_with('fixture', 'fixture@offline', '', resume=True)
