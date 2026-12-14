import os,signal,subprocess,sys,tempfile,time,unittest
from unittest.mock import patch
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT/'ui/backend'))
import factory_isolated_mapping as iso
from console_readiness import LocalizationEvidence,initial_blocker,navigation_blocker,sensor_stamp_fresh

class IsolationTests(unittest.TestCase):
    def setUp(self):
        t=tempfile.TemporaryDirectory();self.addCleanup(t.cleanup)
        self.root=Path(t.name)
        self.factory=self.root/'factory'
        self.job=self.root/'job';self.job.mkdir()
        self.maps=self.factory/'system/map';self.maps.mkdir(parents=True)
        (self.maps/'lite3.pcd').write_bytes(b'KEEP')
        package=self.factory/'slam/install/faster_lio'
        share=package/'share/faster_lio'
        self.launch=share/'launch/mapping_c16.launch.py'
        self.launch.parent.mkdir(parents=True)
        self.launch.write_bytes((ROOT/'restored/factory/slam/src/faster_lio/launch/mapping_c16.launch.py').read_bytes())
        for path in (package/'lib/faster_lio/run_mapping_online',share/'config/c16.yaml'):
            path.parent.mkdir(parents=True);path.write_bytes(b'original')
        self.inputs=iso.prepare(self.factory,self.job)

    def test_factory_function_and_no_private_binary(self):
        source=(self.job/'factory_mapping.launch.py').read_text()
        compile(source,'<adapter>','exec')
        self.assertIn("['generate_launch_description']()",source)
        self.assertNotIn('launch_rviz',source)
        self.assertFalse((self.job/'run_mapping_online').exists())
        self.assertEqual(iso.factory_inputs(self.factory),self.inputs)

    def test_mapping_environment_does_not_inherit_navigation(self):
        with patch.dict(os.environ, {'PYTHONPATH':'/test/nav/install/python','LD_LIBRARY_PATH':'/test/nav/install/lib:/usr/lib/cuda','AMENT_PREFIX_PATH':'/test/nav/install'}):
            env=iso.mapping_environment(self.job)
            self.assertNotIn('AMENT_PREFIX_PATH',env)
            self.assertNotIn('PYTHONPATH',env)
            self.assertEqual(env['LD_LIBRARY_PATH'],'/usr/lib/cuda')
            self.assertIn('nav/install',os.environ['PYTHONPATH'])

    def test_changed_launch_refused(self):
        self.launch.write_text('raise Exception()')
        with self.assertRaises(ValueError):iso.factory_inputs(self.factory)

    def test_refuse_reused_output(self):
        (self.job/'output/lite3.pcd').touch()
        with self.assertRaises(RuntimeError):iso.isolated_command(self.factory,self.job,['true'])

    def test_original_pcd_preserved_and_published_exactly(self):
        payload=b'FIELDS x y z\nSIZE 4 4 4\nPOINTS 1\nDATA binary\n'+bytes(12)
        def finish(command,job):
            (job/'output/lite3.pcd').write_bytes(payload)
            return 0,True
        with patch.object(iso.named,'factory_command',return_value=['true']),patch.object(iso,'run_isolated',finish):
            record=iso.run_capture(self.factory,self.root,'20261214_03',self.job,self.inputs)
        self.assertEqual(record['phase'],'saved')
        self.assertEqual(Path(record['path']).read_bytes(),payload)
        self.assertEqual((self.maps/'lite3.pcd').read_bytes(),b'KEEP')
        self.assertTrue(record['factory_files_unchanged'] and record['originals_unchanged'])

    def test_missing_isolation_is_fatal(self):
        with patch.object(iso.named,'factory_command',return_value=['true']),patch.object(iso,'run_isolated',return_value=(1,False)):
            with self.assertRaises(RuntimeError):iso.run_capture(self.factory,self.root,'test',self.job,self.inputs)
        self.assertFalse((self.job/'test.pcd').exists())

    @unittest.skipUnless(Path('/usr/bin/bwrap').exists(),'requires bubblewrap')
    def test_sigint_and_output_mount(self):
        target=self.maps/'lite3.pcd'
        cmd=iso.isolated_command(self.factory,self.job,[sys.executable,'-c',
            'import signal,time,sys,pathlib; p=pathlib.Path(sys.argv[1]); assert not p.exists(); '
            'signal.signal(2,lambda *_: (p.write_bytes(b"NEW"),sys.exit(0))); '
            'pathlib.Path("ready").touch();time.sleep(6)',str(target)])
        code='import factory_isolated_mapping as i;from pathlib import Path;assert i.run_isolated(%r,Path(%r))==(0,True)'%(cmd,str(self.job))
        p=subprocess.Popen([sys.executable,'-c',code],cwd=ROOT/'ui/backend')
        try:
            for _ in range(100):
                if (self.job/'ready').exists() or p.poll() is not None:break
                time.sleep(.04)
            self.assertTrue((self.job/'ready').exists())
            p.send_signal(signal.SIGINT)
            self.assertEqual(p.wait(timeout=8),0)
            self.assertEqual(target.read_bytes(),b'KEEP')
            self.assertEqual((self.job/'output/lite3.pcd').read_bytes(),b'NEW')
        finally:
            if p.poll() is None:p.terminate();p.wait(timeout=8)

class ReadinessTests(unittest.TestCase):
    def setUp(self):self.now=100.;self.e=LocalizationEvidence(lambda:self.now)
    def test_tf_alone_does_not_prove_ndt_initialization(self):
        self.e.tf_received();self.assertFalse(self.e.snapshot()['ready'])
        for i in range(10):self.e.matching_received(False,.09,.9)
        self.assertFalse(self.e.snapshot()['ready'])
    def test_new_initialpose_requires_later_tf_and_matching(self):
        self.e.tf_received()
        for i in range(5):self.e.matching_received(True,.09,.9)
        self.assertTrue(self.e.snapshot()['ready']);self.e.initial_requested_now()
        for i in range(5):self.e.matching_received(True,.09,.9)
        self.assertFalse(self.e.snapshot()['ready']);self.e.tf_received();self.assertTrue(self.e.snapshot()['ready'])
        self.now+=2;self.assertFalse(self.e.snapshot()['ready'])
    def test_initialpose_allowed_before_nav2_activation(self):
        s={'factory_runtime':True,'initialpose_ready':True,'navigation_active':False}
        self.assertEqual(initial_blocker(s,True,True,False),'')
        self.assertTrue(navigation_blocker(s,True,True,True))
    def test_own_initialpose_echo_does_not_reset_confirmation_twice(self):
        self.e.initial_requested_now((123,4));self.e.tf_received()
        for i in range(5):self.e.matching_received(True,.05,.9)
        self.assertTrue(self.e.snapshot()['ready'])
        self.assertFalse(self.e.initial_requested_now((123,4)))
        self.assertTrue(self.e.snapshot()['ready'])
        self.assertTrue(self.e.initial_requested_now((124,4)))
        self.assertFalse(self.e.snapshot()['ready'])
    def test_sensor_freshness_does_not_mix_unix_and_device_clock(self):
        self.assertTrue(sensor_stamp_fresh(12_000_000_000_000,12_000_100_000_000,99.9,100.))
        self.assertFalse(sensor_stamp_fresh(12_000_000_000_000,12_000_100_000_000,95.,100.))
        self.assertFalse(sensor_stamp_fresh(12_000_000_000_000,1_796_800_000_000_000_000,99.9,100.))
    def test_nan_or_invalid_ndt_is_not_ready(self):
        self.e.tf_received()
        for i in range(6):self.e.matching_received(True,float('nan'),.9)
        self.assertFalse(self.e.snapshot()['ready'])

if __name__=='__main__':unittest.main()
