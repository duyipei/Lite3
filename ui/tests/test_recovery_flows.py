import ast,hashlib,sys,tempfile,unittest
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT/'ui/backend'))
from factory_isolated_mapping import OLD_PREFIX,NEW_PREFIX,isolate_binary,select_executable
from factory_console_map_service import headless_mapping_launch
from console_readiness import LocalizationEvidence,initial_blocker,navigation_blocker,sensor_stamp_fresh

class IsolationTests(unittest.TestCase):
    def test_only_fixed_path_changes_and_keeps_literal_length(self):
        with tempfile.TemporaryDirectory() as d:
            original=Path(d)/'factory';copy=Path(d)/'copy';raw=b'\x7fELFUNCHANGED'+OLD_PREFIX+b'.pcd\0CORE_UNCHANGED'
            original.write_bytes(raw);before=hashlib.sha256(raw).hexdigest();record=isolate_binary(original,copy)
            self.assertEqual(original.read_bytes(),raw);self.assertEqual(len(raw),copy.stat().st_size)
            self.assertEqual(copy.read_bytes(),b'\x7fELFUNCHANGED'+NEW_PREFIX+b'.pcd\0CORE_UNCHANGED')
            self.assertEqual(record['source_sha256'],before);self.assertNotIn(b'\0',NEW_PREFIX)
    def test_unknown_binary_is_rejected_without_copy(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'source';p.write_bytes(b'\x7fELF'+OLD_PREFIX+OLD_PREFIX)
            with self.assertRaises(ValueError):isolate_binary(p,Path(d)/'copy')
            self.assertFalse((Path(d)/'copy').exists())
    def test_factory_mapping_launch_changes_only_executable_and_rviz(self):
        source=(ROOT/'restored/factory/slam/src/faster_lio/launch/mapping_c16.launch.py').read_text()
        result=select_executable(headless_mapping_launch(source),'/private/run_mapping_online')
        compile(result,'<isolated>','exec')
        self.assertIn('fasterlio_config_file',result);self.assertIn('/private/run_mapping_online',result)
        self.assertIn('package=\'faster_lio\'',result)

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
