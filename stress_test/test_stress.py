"""Offline contracts: bounded maps, unchanged sources and isolation gates."""
import argparse
import os
from pathlib import Path
import tempfile
import subprocess
import sys
import time
import json
import signal
import unittest
from unittest.mock import patch

import numpy as np
from PIL import Image
import yaml
from stress_test.core import ROOT,pcd_info,describe_map,make_plan,generate_case,guard_reason,virtual_cloud
from stress_test.factory_launch import isolated_environment,factory_ndt_parameters
from stress_test.run import levels,duties


class StressTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.root=Path(self.temp.name)
        self.maps=[]
        for name,count in [('indoor',4),('outdoor',8)]:
            path=self.root/(name+'.yaml');Image.fromarray(np.full((6,8),254,dtype=np.uint8)).save(str(path.with_suffix('.pgm')))
            meta=dict(image=name+'.pgm',resolution=.5,origin=[-1.,-2.,.3],negate=0,occupied_thresh=.65,free_thresh=.25)
            path.write_text(yaml.safe_dump(meta));data=np.zeros(count,dtype=[('x','<f4'),('y','<f4'),('z','<f4'),('intensity','<f4')])
            data['x']=np.arange(count)*.1;data['y']=.2;data['z']=.4
            header=('VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH %d\nHEIGHT 1\nPOINTS %d\nDATA binary\n'%(count,count)).encode()
            path.with_suffix('.pcd').write_bytes(header+data.tobytes());self.maps.append(path)
    def tearDown(self):self.temp.cleanup()

    def test_plan_uses_outdoor_baseline_and_indoor_comparison(self):
        plan=make_plan(*self.maps,list(range(1,11)))
        self.assertEqual(plan['cases'][0]['points'],4)
        self.assertEqual(plan['cases'][-1]['points'],80)
        self.assertEqual(plan['cases'][-1]['relative_to_indoor_points'],20)
        self.assertEqual(plan['cases'][-1]['cells'],480)

    def test_translated_map_has_real_extra_points_and_originals_unchanged(self):
        source=self.maps[1];before=source.with_suffix('.pcd').read_bytes();case=make_plan(*self.maps,[3])['cases'][1]
        generated=generate_case(case,self.root/'test_only',need_pcd=True)
        info=pcd_info(generated.with_suffix('.pcd'));self.assertEqual(info['points'],24)
        cloud=np.memmap(info['path'],mode='r',dtype=info['dtype'],offset=info['offset'],shape=(24,))
        displacement=8*.5*np.cos(.3)
        np.testing.assert_allclose(cloud['x'][8:16]-cloud['x'][:8],displacement,rtol=1e-6)
        self.assertEqual(len(np.unique(cloud['x'])),24)
        with Image.open(generated.with_suffix('.pgm')) as image:self.assertEqual(image.size,(24,6))
        self.assertEqual(before,source.with_suffix('.pcd').read_bytes())
        with self.assertRaises(FileExistsError):generate_case(case,self.root/'test_only',need_pcd=True)

    def test_display_sampler_is_bounded_and_covers_extended_tiles(self):
        case=make_plan(*self.maps,[10])['cases'][1];cloud=virtual_cloud(case,limit=5)
        self.assertEqual(cloud.shape,(5,3));self.assertGreater(cloud[-1,0],30)

    def test_truncated_pcd_rejected(self):
        file=self.maps[0].with_suffix('.pcd');file.write_bytes(file.read_bytes()[:-1])
        with self.assertRaises(ValueError):pcd_info(file)

    def test_memory_and_thermal_limits(self):
        sample={'memory_bytes':{'MemAvailable':600*1024**2},'max_temperature_c':None}
        self.assertEqual(guard_reason(sample),'memory_reserve')
        sample['memory_bytes']['MemAvailable']=2*1024**3;sample['max_temperature_c']=86
        self.assertEqual(guard_reason(sample),'temperature_limit')
        sample['max_temperature_c']=None;self.assertIsNone(guard_reason(sample))

    def test_navigation_cannot_start_in_production_or_nonlocal_domain(self):
        for domain,local in [('0','0'),('0','1'),('96','0'),('100','1')]:
            with patch.dict(os.environ,ROS_DOMAIN_ID=domain,ROS_LOCALHOST_ONLY=local):
                with self.assertRaises(RuntimeError):isolated_environment()
        with patch.dict(os.environ,ROS_DOMAIN_ID='96',ROS_LOCALHOST_ONLY='1'):isolated_environment()

    def test_factory_ast_changes_only_map_and_never_executes_source(self):
        path=self.root/'nav/src/hdl_localization/launch/lite_localization.launch.py';path.parent.mkdir(parents=True)
        path.write_text("raise RuntimeError('must never execute this source')\ndef launch_hdl_localization_composition():\n return Node(package='hdl_localization',executable='hdl_localization_composition',parameters=[{'globalmap_pcd':'original'},{'ndt_resolution':1.5}],remappings=[('/velodyne_points','/rslidar_points')])\n")
        original=path.read_bytes();kwargs,digest=factory_ndt_parameters(self.root,'/tmp/TEST_ONLY/map.pcd')
        self.assertEqual(kwargs['parameters'],[{'globalmap_pcd':'/tmp/TEST_ONLY/map.pcd'},{'ndt_resolution':1.5}])
        self.assertEqual(original,path.read_bytes())

    def test_level_and_cpu_validation(self):
        self.assertEqual(levels('1-10'),list(range(1,11)));self.assertEqual(duties('0,50,75'),[0,50,75])
        for value in ('0','11','1,1','3-1'):
            with self.assertRaises((argparse.ArgumentTypeError,ValueError)):levels(value)
        for value in ('100','nan','-1'):
            with self.assertRaises(argparse.ArgumentTypeError):duties(value)

    def test_owned_job_stops_when_controller_is_killed(self):
        marker=self.root/'child.json'
        child="import os,signal,time;from pathlib import Path;signal.signal(signal.SIGINT,lambda *_:exit(0));Path(%r).write_text(str(os.getpid()));time.sleep(30)"%str(marker)
        controller="import os,subprocess,sys,time;subprocess.Popen([sys.executable,'-m','stress_test.owned_exec',str(os.getpid()),sys.executable,'-c',%r]);time.sleep(30)"%child
        parent=subprocess.Popen([sys.executable,'-c',controller],cwd=str(ROOT),stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
        pid=None
        try:
            deadline=time.monotonic()+5
            while not marker.exists() and time.monotonic()<deadline:time.sleep(.03)
            self.assertTrue(marker.exists());pid=int(marker.read_text());parent.kill();parent.wait(timeout=2)
            deadline=time.monotonic()+3;stopped=False
            while time.monotonic()<deadline:
                try:
                    raw=Path('/proc',str(pid),'stat').read_text();state=raw[raw.rfind(')')+2:].split()[0]
                    if state=='Z':stopped=True;break
                except FileNotFoundError:stopped=True;break
                time.sleep(.03)
            self.assertTrue(stopped,'Owned test child survived controller death')
        finally:
            if parent.poll() is None:parent.kill();parent.wait(timeout=2)
            if pid:
                try:os.kill(pid,15)
                except ProcessLookupError:pass

    def test_offline_jetson_blocks_before_any_pressure_is_started(self):
        from stress_test import run
        output=self.root/'blocked_run'
        args=['stress','run','--target','both','--seconds','2','--levels','1','--output',str(output),
              '--indoor',str(self.maps[0]),'--outdoor',str(self.maps[1])]
        saved={s:signal.getsignal(s) for s in (signal.SIGTERM,signal.SIGHUP)}
        try:
            with patch.object(sys,'argv',args),patch.object(run.Remote,'check',side_effect=RuntimeError('offline')),patch.object(run,'run_stage') as stage:
                self.assertEqual(run.main(),2);stage.assert_not_called()
            self.assertFalse(json.loads((output/'blocked.json').read_text())['pressure_started'])
        finally:
            for sig,handler in saved.items():signal.signal(sig,handler)


if __name__=='__main__':unittest.main()
