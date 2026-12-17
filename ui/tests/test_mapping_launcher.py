"""Offline factory command and batch lifecycle checks, no ROS or SSH."""
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'ui/backend'))
import factory_console_map_service as service
import factory_isolated_mapping as iso


read_driver_status = service.lidar_status


class MappingLauncher(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.factory = self.root/'factory'
        self.directory = self.factory/'system/map'
        self.directory.mkdir(parents=True)
        (self.root/'results').mkdir()
        self.jobs = Mock(records={}, file=self.root/'results/jobs.json')
        self.jobs.active.return_value = False
        self.jobs.spawn.return_value = {}
        self.service = service.MappingService(self.root,self.factory,self.jobs)
        for target, value in [('lidar_status','原厂雷达驱动运行中'), ('require_idle',None)]:
            mock = patch.object(service,target,return_value=value)
            setattr(self,target,mock.start())
            self.addCleanup(mock.stop)
        prepare = patch.object(iso,'prepare',return_value={})
        prepare.start()
        self.addCleanup(prepare.stop)

    def test_no_sensor_or_preflight_parameters(self):
        entry = self.service.start('field',True,lambda status:dict(ready=True))
        self.jobs.spawn.assert_called_once()
        kind,command,job,marker = self.jobs.spawn.call_args.args
        self.assertEqual(kind,'mapping')
        self.assertFalse((job/'mapping_audit').exists())
        self.assertTrue((job/'Log').is_dir())
        self.assertIn('run_capture',Path(marker).read_text())
        self.assertEqual(entry['name'],'field')

    def test_missing_continuous_observation_blocks_spawn(self):
        for obs in (None,lambda _:dict(ready=False)):
            with self.assertRaisesRegex(ValueError,'传感器数据未就绪'):
                self.service.start('field',True,obs)
        self.jobs.spawn.assert_not_called()

    def test_missing_driver_does_not_spawn(self):
        self.lidar_status.return_value = '未发现雷达驱动'
        with self.assertRaisesRegex(ValueError,'雷达'):
            self.service.start('field',True)
        self.jobs.spawn.assert_not_called()

    def test_driver_scan(self):
        proc = self.root/'proc'
        for i in [1,2]:
            p=proc/str(i)
            p.mkdir(parents=True)
            (p/'cmdline').write_bytes(os.fsencode(self.factory/'driver/install/livox_ros_driver2_node')+b'\0')
            self.assertEqual(read_driver_status(self.factory,proc)=='原厂雷达驱动运行中',i==1)

    def test_operator_and_conflicting_jobs(self):
        with self.assertRaises(ValueError):
            self.service.start('field',False)
        self.jobs.active.return_value=True
        with self.assertRaises(RuntimeError):
            self.service.start('field',True)
        self.jobs.active.return_value=False
        self.require_idle.side_effect=RuntimeError('navigation active')
        with self.assertRaises(RuntimeError):
            self.service.start('field',True)
        self.jobs.spawn.assert_not_called()

    def test_duplicate_name(self):
        (self.directory/'old.yaml').touch()
        prior=self.root/'results/factory_console_mapping_prior'
        prior.mkdir()
        (prior/'pending.pcd').touch()
        for name in ('old','pending','lite3'):
            with self.assertRaises(FileExistsError):
                self.service.start(name,True)
        self.jobs.spawn.assert_not_called()

    def test_open_map_writer(self):
        with (self.directory/'other.pcd').open('wb'):
            with self.assertRaisesRegex(RuntimeError,'写入进程'):
                self.service.start('field',True)
        self.jobs.spawn.assert_not_called()

    def test_finish_required(self):
        log = self.root/'mapping.log'
        for text in ('', '[rviz2-2] finish done', '[run_mapping_online-1] finish done',
                     '[run_mapping_online-1]: process has finished cleanly [pid 12]'):
            log.write_text(text)
            with self.assertRaises(RuntimeError):
                iso.verify_finish(self.root)

    def test_stop_is_scoped_and_idempotent(self):
        self.jobs.records['mapping'] = dict(job=str(self.root),direct_launch=True)
        self.jobs.active.return_value=True
        self.service.stop()
        self.service.stop()
        self.assertTrue((self.root/'stop.request').is_file())
        self.jobs.stop.assert_not_called()

    def test_env_inherits_domain_and_rmw(self):
        with patch.dict(os.environ, ROS_DOMAIN_ID='33',RMW_IMPLEMENTATION='fixture_rmw'):
            env=iso.mapping_environment(self.root)
        self.assertEqual(env['ROS_DOMAIN_ID'],'33')
        self.assertEqual(env['RMW_IMPLEMENTATION'],'fixture_rmw')

    def test_group_signal_reaches_child_and_waits_for_save(self):
        # Parent exits on SIGINT without forwarding, like an interactive launcher.
        job=self.root/'job'
        job.mkdir()
        (job/'mapping').mkdir()
        child="""import signal,sys,time,pathlib
def finish(*unused):
    time.sleep(.35)
    pathlib.Path('child.saved').touch()
    sys.exit(0)
signal.signal(signal.SIGINT,finish)
pathlib.Path('ready').touch()
time.sleep(5)
"""
        parent="""import signal,subprocess,sys,time
signal.signal(signal.SIGINT,lambda *_:sys.exit(0))
subprocess.Popen([sys.executable,'-c',sys.argv[1]])
time.sleep(6)
"""
        cmd=[sys.executable,'-c',parent,child]
        code='from pathlib import Path;import factory_isolated_mapping as iso;assert iso.run_isolated(%r,Path(%r))==(0,True)'%(cmd,str(job))
        proc=subprocess.Popen([sys.executable,'-c',code],cwd=ROOT/'ui/backend')
        try:
            for _ in range(100):
                if (job/'ready').exists() or proc.poll() is not None:break
                time.sleep(.035)
            self.assertTrue((job/'ready').exists())
            proc.send_signal(signal.SIGHUP)
            time.sleep(.15)
            self.assertIsNone(proc.poll())
            self.assertFalse((job/'child.saved').exists())
            (job/'stop.request').touch()
            self.assertEqual(proc.wait(timeout=8),0)
            self.assertTrue((job/'child.saved').exists())
        finally:
            if proc.poll() is None:proc.terminate();proc.wait(timeout=8)
