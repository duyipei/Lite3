"""Regressions for interrupted action servers and repeated UI sessions; no ROS."""
import copy
from pathlib import Path
import signal
import struct
import unittest
from unittest.mock import patch
from ui.core import ConsoleSession
from ui.tests.test_console import local_map
from ui.backend.console_runtime import request_navigation_stop
from ui.backend.console_battery import decode_robot_battery


class ShutdownTests(unittest.TestCase):
    def setUp(self):
        self.now=100.;self.sent=[];self.s=ConsoleSession(self.sent.append,lambda:self.now)
        self.s.hello('epoch');self.s.choose_map('room',local_map());self.s.pending.clear()
        self.state={'type':'state','epoch':'epoch','selected_map':'room','map_files_verified':True,
            'map_matches':True,'pose':{'x':1.,'y':1.,'yaw':0.},'navigation_active':True,
            'factory_runtime':True,'navigation_stoppable':True,'initialpose_ready':True,
            'action_ready':True,'time_synchronized':True,'localization':{'ready':True},
            'active_goal':False,'task_running':False,'navigation_runtime':{'idle':False}}
        self.update();self.s.initial=dict(x=1.,y=1.,yaw=0.);self.s.initial_ready=True;self.sent.clear()

    def update(self,**values):self.state.update(values);self.s.receive(copy.deepcopy(self.state))
    def ack(self,ok=True):self.s.receive(dict(type='reply',epoch='epoch',id=self.sent[-1]['id'],ok=ok))
    def stop_request(self):self.s.finish_navigation();self.ack();self.update();self.ack()

    def test_stop_ack_is_not_exit_confirmation(self):
        self.stop_request();self.assertEqual(self.s.returning['phase'],'stopping')
        self.assertTrue(self.s.initial_ready)
        with self.assertRaises(ValueError):self.s.navigate(self.s.initial,confirmed=True)
        self.assertEqual([c['op'] for c in self.sent],['cancel','stop_navigation'])

    def test_exit_clears_lost_goal_reply_and_allows_next_session(self):
        self.s.navigate(self.s.initial,confirmed=True)  # No acceptance reply ever arrives.
        self.s.finish_navigation();self.ack()
        self.update(navigation_runtime={'idle':True},active_goal=False,factory_runtime=False,
                    navigation_active=False,map_matches=False,pose=None)
        self.assertFalse(self.s.busy);self.assertFalse(self.s.pending);self.assertIsNone(self.s.returning)
        self.assertFalse(self.s.initial_ready);self.assertIsNone(self.s.initial)
        self.s.command('prepare_navigation');self.ack()
        self.update(navigation_runtime={'idle':False},factory_runtime=True,navigation_active=True,
                    map_matches=True,pose={'x':1.,'y':1.,'yaw':0.})
        self.s.set_initial(dict(x=2.,y=2.,yaw=0.));command=self.sent[-1]
        self.s.receive(dict(type='reply',epoch='epoch',id=command['id'],ok=True,initial_tf_sequence=10))
        self.update(pose_sequence=11);self.s.navigate(dict(x=3.,y=3.,yaw=0.),confirmed=True)
        self.assertEqual(self.sent[-1]['op'],'goal')

    def test_lost_cancel_ack_does_not_latch_after_verified_exit(self):
        self.s.finish_navigation();self.update(navigation_runtime={'idle':True})
        self.assertIsNone(self.s.returning);self.assertFalse(self.s.pending)
        self.assertNotIn('stop_navigation',[c['op'] for c in self.sent])

    def test_stop_timeout_does_not_unlock_or_retry_motion(self):
        self.stop_request();self.now+=21;self.update();self.s.tick()
        self.assertTrue(self.s.exit_unconfirmed);self.assertTrue(self.s.uncertain)
        self.assertIsNone(self.s.returning)
        with self.assertRaises(ValueError):self.s.navigate(dict(x=2,y=2,yaw=0),confirmed=True)
        self.assertNotIn('goal',[c['op'] for c in self.sent])

    def test_missing_cancel_reply_has_bounded_wait(self):
        self.s.finish_navigation();self.now+=7;self.update();self.s.tick()
        self.assertIsNone(self.s.returning);self.assertFalse(self.s.pending)
        self.assertTrue(self.s.exit_unconfirmed)

    def test_repeat_stop_does_not_send_duplicate(self):
        self.stop_request()
        with self.assertRaises(ValueError):self.s.finish_navigation()
        self.assertEqual(len(self.sent),2)

    def test_send_error_does_not_leave_pending_request(self):
        def fail(command):raise ValueError('test disconnect')
        self.s.send=fail
        with self.assertRaises(ValueError):self.s.command('goal',point=self.s.initial)
        self.assertFalse(self.s.pending)

    def test_noninteractive_launch_receives_only_one_sigint(self):
        args=['/usr/bin/python3','/opt/ros/foxy/bin/ros2','launch','--noninteractive','/home/ysc/lite3_patrol_project/console_v2/results/job/native_named.launch.py']
        with patch('ui.backend.console_runtime.launch_candidates',return_value=[(123,'456',args)]),patch('ui.backend.console_runtime.os.kill') as kill:
            self.assertEqual(request_navigation_stop(),123)
            kill.assert_called_once_with(123,signal.SIGINT)


class BatteryProtocolTests(unittest.TestCase):
    def payload(self,value):
        data=bytearray(220);struct.pack_into('<iii',data,0,2305,208,1);struct.pack_into('<d',data,188,value)
        return data

    def test_percent_units_and_empty_battery_are_preserved(self):
        self.assertEqual(decode_robot_battery(self.payload(67)),67)
        self.assertEqual(decode_robot_battery(self.payload(0)),0)
        self.assertEqual(decode_robot_battery(self.payload(100)),100)

    def test_corrupt_and_unknown_packets_are_rejected(self):
        for value in [float('nan'),float('inf'),-1,101]:self.assertIsNone(decode_robot_battery(self.payload(value)))
        data=self.payload(67);struct.pack_into('<i',data,4,200)
        self.assertIsNone(decode_robot_battery(data));self.assertIsNone(decode_robot_battery(data[:-1]))


if __name__=='__main__':unittest.main()
