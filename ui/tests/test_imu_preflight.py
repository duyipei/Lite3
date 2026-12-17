"""Synthetic fixtures only. No ROS, SSH, device or production threshold values."""
import csv
import json
import math
import os
import tempfile
import unittest
from types import SimpleNamespace as Obj
from unittest.mock import Mock, patch
from pathlib import Path
from ui.backend.imu_preflight import (CALIBRATION, Preflight, sample, stamp, evaluate,
                                      environment, CAPACITY)

# Test-only calibrated sensor: body axes identical to sensor.
TEST = dict(CALIBRATION, frame_id='fixture', acc_unit='m/s²', gyro_unit='rad/s',
            gravity_range=[9.7, 9.9], acc_std_max=.1, norm_std_max=.1,
            gyro_std_max=.01, gyro_mean_norm_max=.01,
            body_from_sensor=[[1,0,0],[0,1,0],[0,0,1]], upright_sign=1,
            reference_deg=[0,0], tolerance_deg=[1,1],
            orientation_body_verified=True, orientation_tolerance_deg=1)


def message(i, roll=0, pitch=0):
    r,p = map(math.radians, (roll, pitch))
    sr,cr = math.sin(r/2), math.cos(r/2)
    sp,cp = math.sin(p/2), math.cos(p/2)
    return Obj(header=Obj(frame_id='fixture',stamp=Obj(sec=10+i//100, nanosec=i%100*10000000)),
               linear_acceleration=Obj(x=-9.81*math.sin(p),y=9.81*math.sin(r)*math.cos(p),
                                       z=9.81*math.cos(r)*math.cos(p)),
               angular_velocity=Obj(x=0.,y=0.,z=0.),
               orientation=Obj(x=sr*cp,y=cr*sp,z=-sr*sp,w=cr*cp),
               orientation_covariance=[.01,0,0,0,.01,0,0,0,.01])


def data(**angles):
    return [sample(message(i, **angles), 20+i/100) for i in range(401)]


class Statistics(unittest.TestCase):
    def test_level(self):
        a=evaluate(data(),24,TEST)
        self.assertEqual(a['status'],'READY')
        self.assertEqual(a['samples'],401)
        self.assertAlmostEqual(a['median_hz'],100)
        self.assertAlmostEqual(a['norm_mean'],9.81)

    def test_roll(self):
        a=evaluate(data(roll=8),24,TEST)
        self.assertEqual(a['stability'],'通过')
        self.assertEqual(a['status'],'WARNING')
        self.assertAlmostEqual(a['roll_deg'],8)
        self.assertEqual(a['reasons'],['姿态偏离站立基准'])

    def test_pitch(self):
        a=evaluate(data(pitch=-6),24,TEST)
        self.assertAlmostEqual(a['pitch_deg'],-6)
        self.assertEqual(a['stability'],'通过')
        self.assertEqual(a['level'],'偏离基准')

    def test_reference(self):
        self.assertEqual(evaluate(data(roll=4,pitch=2),24,
                                  dict(TEST,reference_deg=[4,2]))['status'],'READY')

    def test_uncalibrated(self):
        a=evaluate(data(roll=8),24,CALIBRATION)
        self.assertEqual((a['status'],a['level'],a['stability']),('WARNING','未标定','未标定'))
        self.assertNotIn('姿态偏离站立基准',a['reasons'])

    def test_installation(self):
        cfg=dict(TEST, body_from_sensor=[[0,-1,0],[1,0,0],[0,0,1]])
        a=evaluate(data(roll=6),24,cfg)
        self.assertAlmostEqual(a['pitch_deg'],6)
        self.assertIn('四元数与重力方向不一致',a['reasons'])

    def test_accelerometer(self):
        rows=data()
        rows[::2]=[r._replace(acc=(1,0,9.81)) for r in rows[::2]]
        self.assertIn('加速度波动超限',evaluate(rows,24,TEST)['reasons'])

    def test_gyroscope(self):
        rows=data()
        rows[::2]=[r._replace(gyro=(0,1,0)) for r in rows[::2]]
        self.assertIn('角速度波动超限',evaluate(rows,24,TEST)['reasons'])

    def test_gap_and_stale(self):
        rows=data()
        self.assertEqual(evaluate(rows,25,TEST)['status'],'REJECT')
        self.assertEqual(evaluate(rows[:140]+rows[200:],24,TEST)['status'],'REJECT')

    def test_stamp(self):
        rows=data()
        for n in (0,30000000,50000000,1000000000):
            rows[4]=rows[4]._replace(nanosec=n)
            self.assertEqual(evaluate(rows,24,TEST)['status'],'REJECT')

    def test_short(self):
        for n in (0,1,100):
            self.assertEqual(evaluate(data()[:n],21,TEST)['status'],'REJECT')

    def test_invalid(self):
        rows=data()
        for val in (math.nan,math.inf):
            rows[5]=rows[5]._replace(acc=(val,0,9))
            self.assertEqual(evaluate(rows,24,TEST)['status'],'REJECT')

    def test_frame(self):
        rows=data()
        for f in ('','other'):
            rows[6]=rows[6]._replace(frame=f)
            self.assertEqual(evaluate(rows,24,TEST)['status'],'REJECT')

    def test_orientation(self):
        rows=data()
        for invalid in [dict(quat=(0,0,0,0)),dict(covariance=(-1,)*9),dict(covariance=(0,)*9)]:
            copy=rows.copy()
            copy[5]=rows[5]._replace(**invalid)
            a=evaluate(copy,24,TEST)
            self.assertEqual(a['status'],'WARNING')
            self.assertNotIn('orientation_error_deg',a)

    def test_environment(self):
        e=environment({'ROS_DOMAIN_ID':'0','CYCLONEDDS_URI':'secret','TOKEN':'secret'})
        self.assertNotIn('secret',str(e))
        self.assertTrue(e['CYCLONEDDS_URI_set'])


class Sequence(unittest.TestCase):
    def setUp(self):
        tmp=tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.t=20.
        self.g=Preflight(tmp.name, TEST, lambda:self.t)
        self.driver=Mock(return_value={'reused':True})
        self.g.begin('fixture',123,self.driver)
        self.cmd=dict(name='fixture',attempt=self.g.state['attempt'],operator_confirmed=True)
        self.start=Mock()

    def feed(self):
        for i in range(1,401):
            self.t=20+i/100
            self.g.receive(message(i))
            if i%50==0:
                self.g.poll(self.t-.1)

    def launch(self):
        return self.g.launch(self.cmd,self.t,self.start)

    def read(self,file):
        return json.loads((self.g.audit/(file+'.json')).read_text())

    def test_timeout_without_start(self):
        self.t+=16
        self.g.poll(0)
        with self.assertRaises(ValueError):self.launch()
        self.start.assert_not_called()
        self.assertEqual(self.read('imu_preflight')['status'],'REJECT')

    def test_wait_and_once(self):
        with self.assertRaises(ValueError):self.launch()
        self.feed()
        self.start.assert_not_called()
        self.launch()
        with self.assertRaises(ValueError):self.launch()
        self.start.assert_called_once_with(self.g.job)
        self.driver.assert_called_once()
        with (self.g.audit/'imu_preflight.csv').open() as f:
            samples=list(csv.DictReader(f))
        self.assertEqual(int(samples[-1]['stamp_ns']),stamp(self.g.rows[-1]))
        self.assertEqual(len(samples),self.read('imu_preflight')['samples'])

    def test_manual_warning(self):
        self.g.config=CALIBRATION
        self.feed()
        with self.assertRaises(ValueError):self.launch()
        self.start.assert_not_called()
        self.cmd['warning_confirmed']=True
        self.launch()
        with self.assertRaises(ValueError):self.launch()
        self.start.assert_called_once()
        self.assertTrue(self.read('imu_preflight')['warning_confirmed'])

    def test_new_fault_during_review(self):
        self.feed()
        self.t+=.01
        self.g.receive(message(400))
        self.cmd['warning_confirmed']=True
        with self.assertRaises(ValueError):self.launch()
        self.start.assert_not_called()
        self.assertEqual(self.read('imu_preflight')['status'],'REJECT')

    def test_duplicate_and_wrong_name(self):
        with self.assertRaises(ValueError):self.g.begin('next',124,self.driver)
        self.driver.assert_called_once()
        self.feed()
        self.cmd['name']='other'
        with self.assertRaises(ValueError):self.launch()
        self.start.assert_not_called()

    def test_bounded(self):
        for i in range(6000):
            self.t+=.001
            self.g.receive(message(i))
        self.assertLessEqual(len(self.g.buffer),CAPACITY)
        self.assertLessEqual(self.t-self.g.buffer[0].received,5)

    def test_startup_log(self):
        self.feed()
        self.launch()
        self.t+=.01
        self.g.receive(message(401))
        (self.g.job/'mapping.log').write_text(
            '[run_mapping_online-1] I0101 10:01:02.000003 123 imu_processing.cc:245] IMU Initial Done')
        self.g.poll(self.t)
        self.t+=4
        self.g.poll(self.t)
        t=self.read('startup_timeline')
        self.assertEqual(t['imu_initial_done_log'],'I0101 10:01:02.000003')
        self.assertEqual(t['startup_samples'],1)
        self.assertIsNone(self.read('ros_environment')['launch'])
        self.assertTrue((self.g.audit/'imu_startup.csv').exists())

    def test_disconnect(self):
        self.feed()
        self.g.poll(self.t,closing=True)
        with self.assertRaises(ValueError):self.launch()
        self.start.assert_not_called()

    def test_no_lidar(self):
        for i in range(1,161):
            self.t+=.1
            self.g.receive(message(i))
            self.g.poll(0)
        self.assertEqual(self.g.state['status'],'REJECT')
        self.assertIn('雷达',self.g.state['reasons'][-1])
        with self.assertRaises(ValueError):self.launch()
        self.start.assert_not_called()

    def test_expiry_and_attempt_isolation(self):
        self.feed()
        old=self.g.job
        self.t+=31
        self.g.poll(self.t)
        self.g.begin('fixture',200,self.driver)
        self.assertNotEqual(old,self.g.job)
        self.assertEqual(self.g.rows,[])
        self.assertEqual(json.loads((old/'mapping_audit/imu_preflight.json').read_text())['status'],'REJECT')
        with self.assertRaises(ValueError):self.launch()
        self.start.assert_not_called()

    def test_launch_log_and_raw_precision(self):
        self.feed()
        self.launch()
        logs=self.g.job/'ros_logs'/'fixture'
        logs.mkdir(parents=True)
        (logs/'launch.log').write_text('1234.5678 [INFO] [run_mapping_online-1]: process started with pid [123]')
        self.g.poll(self.t)
        t=self.read('startup_timeline')
        self.assertEqual(t['faster_lio_started_unix'],'1234.5678')
        self.assertEqual(t['faster_lio_pid'],123)
        self.assertEqual(t['lidar_action'],'reused')
        with (self.g.audit/'imu_preflight.csv').open() as f:
            row=next(csv.DictReader(f))
        self.assertEqual(float(row['acc_z']),self.g.rows[0].acc[2])
        self.assertEqual(float(row['cov_0']),self.g.rows[0].covariance[0])

    def test_review_change(self):
        self.feed()
        self.t+=.01
        msg=message(401)
        msg.angular_velocity.x=5
        self.g.receive(msg)
        with self.assertRaises(ValueError):self.launch()
        self.start.assert_not_called()
        self.assertEqual(self.g.state['status'],'REJECT')


    def test_bootstrap_excludes_preflight(self):
        import shlex, ast, base64, zlib
        from ui.backend.factory_console_model import bootstrap_command, COMMANDS
        code=shlex.split(bootstrap_command(Path(__file__).resolve().parents[1]/'backend','ysc@lite'))[-1]
        self.assertNotIn("'imu_preflight'",code)
        blob=next(n.value for n in ast.walk(ast.parse(code))
                  if isinstance(n, ast.Constant) and isinstance(n.value,str) and len(n.value)>10000)
        packed=json.loads(zlib.decompress(base64.b64decode(blob)))
        self.assertNotIn('imu_preflight',packed)
        self.assertNotIn('preflight_mapping',COMMANDS)
        self.assertNotIn('preflight',packed['factory_console_agent'])
        self.assertNotIn('preflight',packed['factory_console_map_service'])
        compile(code,'<local-only>','exec')

    def test_nonfinite_quaternion(self):
        rows=data()
        rows[1]=rows[1]._replace(quat=(math.nan,0,0,0))
        self.assertEqual(evaluate(rows,24,TEST)['status'],'REJECT')


class DirectMappingWidget(unittest.TestCase):
    def test_start_uses_script_after_confirmation_and_idle_navigation(self):
        os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
        from PyQt5.QtWidgets import QApplication
        from ui.window import ConsoleWindow
        self.app = QApplication.instance() or QApplication([])
        window = ConsoleWindow()
        window.timer.stop()
        self.addCleanup(window.close)
        window.session.command = Mock()
        window.session.connected = True
        window.session.seen = window.session.clock()
        window.session.state = {'navigation_runtime': {'idle': True}}
        window.map_endpoint = ('fixture@offline', '/fixture/custom-key')
        with tempfile.TemporaryDirectory() as directory, patch('ui.window.STORE', Path(directory)), \
                patch.object(window.mapping_process, 'start') as launch:
            window.mapping_name.setText('local_test')
            window.start_mapping()
            launch.assert_not_called()
            window.mapping_confirm.setChecked(True)
            window.start_mapping()
            launch.assert_called_once_with('local_test', 'fixture@offline', '/fixture/custom-key', resume=False)
            self.assertFalse(window.mapping_confirm.isChecked())
            window.session.state['navigation_runtime']['idle'] = False
            window.mapping_confirm.setChecked(True)
            window.start_mapping()
            launch.assert_called_once()
        window.session.command.assert_not_called()
