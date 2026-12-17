import os,signal,subprocess,sys,tempfile,time,unittest
from unittest.mock import patch, Mock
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
        self.launch.write_bytes(b'mock launch')
        for key,value in [('PINS',{str(self.launch):iso.named.sha256(self.launch)}),('ROOT',self.factory)]:
            mock=patch.object(iso.flow,key,value)
            mock.start()
            self.addCleanup(mock.stop)
        driver=patch.object(iso,'wait_driver')
        driver.start()
        self.addCleanup(driver.stop)
        self.inputs=iso.prepare(self.factory,self.job)

    def test_factory_function_and_no_private_binary(self):
        for stage in ('mapping',):
            self.assertTrue((self.job/(stage+'.launch.py')).exists())
            script=iso.mapping_command(self.factory,self.job)[2]
            self.assertIn('exec ros2 launch',script)
            for fragment in ('--noninteractive','sigterm_timeout','--ros-args','ROS_DOMAIN_ID','RMW_IMPLEMENTATION'):
                self.assertNotIn(fragment,script)
        self.assertFalse((self.job/'run_mapping_online').exists())
        self.assertEqual(iso.factory_inputs(self.factory),self.inputs)

    def test_mapping_environment_preserves_ssh_paths(self):
        with patch.dict(os.environ, {'PYTHONPATH':'/test/nav/install/python','LD_LIBRARY_PATH':'/test/nav/install/lib:/usr/lib/cuda','AMENT_PREFIX_PATH':'/test/nav/install'}):
            env=iso.mapping_environment(self.job)
            self.assertEqual(env,dict(os.environ))
            self.assertEqual(env['PYTHONPATH'],os.environ['PYTHONPATH'])
            self.assertIn('nav/install',os.environ['PYTHONPATH'])

    def test_changed_launch_refused(self):
        self.launch.write_text('raise Exception()')
        with self.assertRaises(ValueError):iso.factory_inputs(self.factory)

    def test_original_pcd_preserved_and_published_exactly(self):
        payload=b'FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nWIDTH 1\nHEIGHT 1\nPOINTS 1\nDATA binary\n'+bytes(12)
        (self.job/'inputs.ready').touch()
        def finish(command,job,cwd):
            self.assertEqual(cwd,self.root)
            self.assertFalse((self.maps/'lite3.pcd').exists())
            markers=['finishing mapping','current scan saved to '+str(self.maps/'lite3.pcd'),
                     'finish done','process has finished cleanly']
            (job/'mapping.log').write_text(''.join('[run_mapping_online-1] '+m+'\n' for m in markers))
            (self.maps/'lite3.pcd').write_bytes(payload)
            return 0,True
        with patch.object(iso,'run_isolated',finish),patch.object(Path,'home',return_value=self.root):
            record=iso.run_capture(self.factory,self.root,'field',self.job,self.inputs)
        self.assertEqual(record['phase'],'pcd_saved')
        self.assertTrue(record['finish_verified'])
        self.assertFalse(record['trajectory'])
        self.assertEqual(record['sha256'],iso.named.sha256(self.maps/'lite3.pcd'))
        self.assertEqual(Path(record['path']).read_bytes(),payload)
        self.assertEqual(Path(record['backup']).read_bytes(),b'KEEP')

    def test_missing_finish_is_fatal(self):
        (self.job/'inputs.ready').touch()
        (self.job/'mapping.log').touch()
        with patch.object(iso,'run_isolated',return_value=(0,True)),patch.object(Path,'home',return_value=self.root):
            with self.assertRaises(RuntimeError):iso.run_capture(self.factory,self.root,'test',self.job,self.inputs)
        self.assertIn('PCD_SAVE_FAILED',(self.job/'mapping_result.json').read_text())

    def test_init_motion_marks_map_invalid(self):
        (self.job/'inputs.ready').touch()
        iso.diag.write(self.job/'mapping/sensor_snapshot.json',
                       dict(ready=True,identity=iso.diag.identity(iso.diag.processes(self.factory))))
        def finish(command,job,cwd):
            iso.diag.write(job/'mapping/init_static.json',
                           dict(state='failed',reason_text='初始化期间检测到运动'))
            (job/'mapping.log').write_text('')
            return 0,True
        with patch.object(iso,'run_isolated',finish),patch.object(Path,'home',return_value=self.root):
            with self.assertRaisesRegex(RuntimeError,'本次建图无效'):
                iso.run_capture(self.factory,self.root,'test',self.job,self.inputs)
        self.assertIn('INIT_STATIC_FAILED',(self.job/'mapping_result.json').read_text())

    def test_refuse_link(self):
        link=self.root/'link'
        link.symlink_to(self.maps/'lite3.pcd')
        with self.assertRaises(ValueError):iso.preserve(link,self.job)
        self.assertEqual(link.read_bytes(),b'KEEP')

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
