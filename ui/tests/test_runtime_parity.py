"""No ROS daemon, SSH or robot required."""
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[2]
BACK=ROOT/'ui/backend'
sys.path.insert(0,str(BACK))
import mapping_diagnostics as d
import factory_console_agent as agent
import factory_console_model as model
import factory_mapping_orchestrator as flow
import factory_isolated_mapping as launch


class Parity(unittest.TestCase):
    def setUp(self):
        tmp=tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root=Path(tmp.name)
        self.window=d.Window(2)
        self.ps={k:[dict(pid=i,start_ticks=str(i),factory=True)] for i,k in enumerate(d.TOPICS,10)}
        self.pubs={t:[NS(node_name=n,topic_type=ty)] for t,n,ty,*_ in d.TOPICS.values()}
        self.node=NS(get_publishers_info_by_topic=self.pubs.get)

    def receive(self,i,stamp=None):
        for k in d.TOPICS:
            h=NS(stamp=NS(sec=1+i//10,nanosec=(i%10)*100000000),
                 frame_id='base_link' if k=='imu' else 'rslidar')
            if stamp is not None:
                h.stamp=stamp
            self.window.receive(k,NS(header=h,width=8,height=1,
                linear_acceleration=NS(x=0,y=0,z=9.8),angular_velocity=NS(x=0,y=0,z=0)),i/10)
        return self.window.check(self.node,self.ps,i/10)

    def warm(self):
        self.assertFalse(self.receive(0)['ready'])
        result=self.receive(1)
        self.assertTrue(result['ready'])
        return result

    def test_continuous_both(self):
        result=self.warm()
        self.assertEqual(result['lidar']['hz'],10)
        self.assertEqual(result['imu']['frame'],'base_link')
        self.assertEqual(d.Window().seconds,30)
        self.assertTrue(result['ready'])

    def test_missing_motion(self):
        self.ps['imu']=[]
        self.assertIn('motion_receiver',self.receive(1)['last_reason'])

    def test_restart_same_pid(self):
        self.warm()
        self.ps['imu'][0]['start_ticks']='111'
        state=self.receive(22)
        self.assertTrue(state['changes'])
        self.assertFalse(state['ready'])

    def test_duplicate_or_wrong_publishers(self):
        self.warm()
        self.pubs['/rslidar_points']*=2
        self.assertFalse(self.receive(22)['ready'])
        self.pubs['/rslidar_points'].pop()
        self.pubs['/imu/data'][0].topic_type='other'
        self.assertFalse(self.receive(23)['imu']['ok'])

    def test_header_jump(self):
        self.warm()
        self.assertFalse(self.receive(22,NS(sec=200,nanosec=0))['ready'])

    def test_repeat_stamp(self):
        self.warm()
        self.assertFalse(self.receive(22,NS(sec=3,nanosec=100000000))['ready'])

    def test_gap_restarts(self):
        self.warm()
        self.assertFalse(self.window.check(self.node,self.ps,3)['ready'])
        self.assertFalse(self.receive(31)['ready'])
        self.assertTrue(self.receive(32)['imu']['interruptions'])

    def test_recheck_before_exec(self):
        state=self.warm()
        cache=self.root/'cache'
        with patch.object(d,'cache',return_value=cache):
            d.write(self.root/'sensor_snapshot.json',dict(state,observer_pid=3))
            d.write(cache,dict(status=state,mono=time.monotonic()))
            d.confirm_current(self.root)
            d.write(cache,dict(status=state,mono=time.monotonic()-5))
            with self.assertRaises(ValueError):
                d.confirm_current(self.root)

    def test_imu_stats(self):
        state=self.warm()
        cap=d.Capture()
        cap.start=2
        packet=dict(self.window.rows,status=state,mono=time.monotonic())
        cap.add(packet)
        cap.add(packet)
        summary=cap.summary()
        self.assertEqual(summary['samples'],2)
        self.assertAlmostEqual(summary['norm_mean'],9.8)
        self.assertTrue(summary['monotonic'])
        self.assertEqual(summary['headers']['lidar'][0][1],1000000000)

    def test_log_reader_incremental(self):
        file=self.root/'mapping.log'
        events={}
        file.write_text('I1215 14:57:57.900377 starting loop\ntimeout frame\nIMU Init')
        offset=d.events(file,events)
        with file.open('a') as f:
            f.write('ial Done\ntimeout frame\nNo point, skip this scan!\n[ mapping ]: In num: 6\n')
        d.events(file,events,offset)
        self.assertEqual(events['timeout_frame']['count'],2)
        self.assertIn('imu_done',events)
        self.assertIn('monotonic',events['imu_done'])
        self.assertIn('empty_scan',events)
        self.assertIn('first_cloud',events)
        self.assertEqual(events['starting_loop']['log_time'],'1215 14:57:57.900377')

    def test_initialization_static_passes_and_checks_timing(self):
        done=10.0
        rows=[[done-1+i*.01,0,'base_link',0,0,9.8,0,0,0] for i in range(401)]
        self.assertEqual(d.initialization_static(rows,done,done+1)['state'],'checking')
        result=d.initialization_static(rows,done,done+3)
        self.assertEqual(result['state'],'passed')
        self.assertEqual(result['reason'],'')
        self.assertAlmostEqual(result['pre']['acc_norm_mean'],9.8)
        self.assertEqual(result['pre']['samples'],101)

    def test_initialization_static_detects_motion_and_tilt(self):
        done=10.0
        base=[[done-1+i*.01,0,'base_link',0,0,9.8,0,0,0] for i in range(401)]
        moving=[list(r) for r in base]
        for r in moving[150:400]:
            r[6]=1.0
        result=d.initialization_static(moving,done,done+3)
        self.assertEqual(result['state'],'failed')
        self.assertIn('post_gyro',result['reason'])
        tilted=[list(r) for r in base]
        for r in tilted:
            r[3],r[4],r[5]=0.9,0.0,9.7
        result=d.initialization_static(tilted,done,done+3)
        self.assertEqual(result['state'],'failed')
        self.assertIn('pre_tilt',result['reasons'])

    def test_initialization_static_requires_imu_samples(self):
        done=10.0
        result=d.initialization_static([],done,done+3)
        self.assertEqual(result['state'],'failed')
        self.assertIn('insufficient',result['reason'])
        self.assertEqual(d.initialization_static([],None)['state'],'waiting')

    def test_environment_whitelist(self):
        env=d.environment(dict(d.EXPECTED,TOKEN='secret',CYCLONEDDS_URI='secret'))
        self.assertNotIn('secret',json.dumps(env))
        self.assertEqual(env['ROS_DISTRO'],'foxy')

    def test_bootstrap_original_env(self):
        prefix=model.bootstrap_command(BACK,'ysc@lite').split('source /opt')[0]
        result=subprocess.run(['bash','-c',prefix+"""export AMENT_PREFIX_PATH=/nav/install
exec python3 -c 'import factory_console_agent as a;print(a.SSH_ENV["AMENT_PREFIX_PATH"])'"""],
            env=dict(os.environ,AMENT_PREFIX_PATH='/original'),cwd=BACK,check=True,capture_output=True)
        self.assertEqual(result.stdout.strip(),b'/original')

    def test_command_order(self):
        cmd=launch.mapping_command(flow.ROOT,self.root)
        self.assertEqual(cmd[:2],['/bin/bash','-lc'])
        script=cmd[2]
        order=[script.index(k) for k in ('/opt/ros/foxy','/slam/install','cd /home/ysc','exec ros2 launch')]
        self.assertEqual(order,sorted(order))
        for k in ['bwrap','env -i','PYTHONPATH','/nav/','LaunchService','run_mapping_online']:
            self.assertNotIn(k,script)

    def test_action_identity(self):
        class Declaration: pass
        class Node:
            def __init__(self,p,e):
                self._Node__package=p
                self._Node__node_executable=e
                self._Node__parameters=[{'x':2}]
                self._Node__remappings=[('a','b')]
        original=[Declaration(),Node('faster_lio','run_mapping_online'),Node('rviz2','rviz2')]
        kept=flow.select(original,'mapping',Node,Declaration)
        self.assertEqual(kept,original[:-1])
        self.assertIs(kept[1],original[1])
        self.assertEqual(flow.describe(kept[1])['remappings'],[['a','b']])
        self.assertEqual(flow.describe(kept[1])['parameters'],[{'x':2}])
        with self.assertRaises(ValueError):
            flow.select(original[::-1],'mapping',Node,Declaration)

    def test_manual_no_ros(self):
        tools=self.root/'navigation/tools'
        tools.mkdir(parents=True)
        (self.root/'ui').symlink_to(ROOT/'ui')
        script=tools/'capture_factory_manual_baseline.sh'
        shutil.copy(ROOT/'navigation/tools'/script.name,script)
        self.assertNotIn('ros2 ',script.read_text())
        out=Path(subprocess.check_output([script,'--seconds','1'],cwd=self.root,text=True).splitlines()[0])
        self.assertEqual(d.read(out/'runtime_environment.json')['cwd'],str(self.root))
        self.assertEqual(d.read(out/'imu_initialization.json')['status'],'unavailable')

    def test_actual_self_snapshot(self):
        row=d.process(Path('/proc',str(os.getpid())))
        self.assertEqual(row['pgid'],os.getpgid(0))
        self.assertEqual(row['exe'],os.path.realpath(sys.executable))
        self.assertGreater(row['started'],0)

    def test_adapt_installed_action_tree_and_hash(self):
        class DeclareLaunchArgument:
            name='cfg'
            default_value='file'
        class Node:
            def __init__(self,p,e):
                self._Node__package=p
                self._Node__node_executable=e
                self._Node__node_name='node'
                self._Node__node_namespace='ns'
                self._Node__parameters=['original']
                self._Node__remappings=[['topic','original']]
        acts=[DeclareLaunchArgument(),Node('faster_lio','run_mapping_online'),Node('rviz2','rviz2')]
        package=self.root/'slam/install/faster_lio'
        package.mkdir(parents=True)
        (self.root/'mapping').mkdir()
        f=package/'mapping_c16.launch.py'
        f.write_text('fixture')
        modules={'launch':NS(LaunchDescription=lambda kept:NS(entities=kept)),
                 'launch.actions':NS(DeclareLaunchArgument=DeclareLaunchArgument),
                 'launch_ros.actions':NS(Node=Node),
                 'ament_index_python.packages':NS(get_package_prefix=lambda _:str(package))}
        with patch.dict(sys.modules,modules),patch.multiple(flow,ROOT=self.root,PINS={
                str(f):hashlib.sha256(f.read_bytes()).hexdigest()}),patch.object(flow.runpy,'run_path',
                return_value={'generate_launch_description':lambda:NS(entities=acts)}):
            result=flow.adapt('mapping',self.root)
            self.assertIs(result.entities[1],acts[1])
            audit=d.read(self.root/'mapping/launch_actions.json')
            self.assertEqual(audit['after'],audit['before'][:-1])
            self.assertEqual(audit['removed']['package'],'rviz2')
            f.write_text('changed')
            with self.assertRaises(ValueError):
                flow.adapt('mapping',self.root)

    def test_no_continuous_sensor_window_in_ssh_command(self):
        with patch.dict(os.environ,LITE3_SENSOR_WINDOW='48'):
            command=model.bootstrap_command(BACK,'ysc@lite')
        self.assertNotIn('LITE3_SENSOR_WINDOW',command)
