import base64
from array import array
import copy
import json
import math
import os
from pathlib import Path
import struct
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch
import zlib
import numpy as np
from ui.core import ConsoleSession,check_route
from ui.backend.factory_rviz_state import grid_descriptor
from ui.backend.factory_console_model import route_document,COMMANDS,encode_frame,Decoder,bootstrap_command
from ui.backend.console_cloud import sample_xyz,transform_xyz,encode_cloud,decode_cloud
from ui.backend.console_runtime import launch_matches


def local_map():
    data=array('b',[0]*100)
    return {'descriptor':grid_descriptor(data,10,10,.5,[0,0,0],[0,0,0,1]),'data':data}


class SessionTests(unittest.TestCase):
    def setUp(self):
        self.now=100.;self.sent=[];self.s=ConsoleSession(self.sent.append,lambda:self.now)
        self.s.hello('epoch');self.s.choose_map('room',local_map());self.s.pending.clear();self.sent.clear()
        self.state={'type':'state','epoch':'epoch','selected_map':'room','map_files_verified':True,
                    'map_matches':True,'pose':{'x':1.,'y':1.,'yaw':0},'time_synchronized':True,
                    'action_ready':True,'factory_runtime':True,'initialpose_ready':True,'navigation_active':True,'localization':{'ready':True},'active_goal':False,'task_running':False,'token':'token'}
        self.s.receive(self.state);self.s.initial={'x':1,'y':1,'yaw':.3};self.s.initial_ready=True
    def ack(self,ok=True):
        command=self.sent[-1]
        self.s.receive(dict(type='reply',epoch='epoch',id=command['id'],ok=ok,message='reply'))
    def update(self,**kwargs):
        self.state.update(kwargs);self.s.receive(copy.deepcopy(self.state))
    def test_return_waits_for_ack_and_new_inactive_state(self):
        self.update(active_goal=True,task_running=True)
        self.s.return_home(True);self.assertEqual(self.sent[-1]['op'],'cancel')
        self.update(active_goal=False,task_running=False);self.assertEqual(len(self.sent),1)
        self.ack();self.assertEqual(len(self.sent),1)
        self.update(active_goal=False);self.assertEqual(self.sent[-1]['op'],'goal')
        self.assertEqual(self.sent[-1]['point'],self.s.initial)
        self.update();self.assertEqual(len(self.sent),2)
    def test_cancel_rejected_never_returns(self):
        self.s.return_home(True);self.ack(False);self.update();self.assertEqual(len(self.sent),1)
    def test_busy_state_does_not_send_return(self):
        self.s.return_home(True);self.ack();self.update(active_goal=True)
        self.assertEqual(len(self.sent),1)
    def test_disconnect_does_not_replay(self):
        self.s.return_home(True);self.s.disconnect();self.s.hello('new')
        self.s.receive({**self.state,'epoch':'new'});self.assertEqual(len(self.sent),1)
    def test_old_epoch_reply_is_ignored(self):
        self.s.return_home(True)
        self.s.receive(dict(type='reply',epoch='old',id=self.sent[-1]['id'],ok=True))
        self.update();self.assertEqual(len(self.sent),1)
    def test_timeout_abandons_return(self):
        self.s.return_home(True);self.ack();self.now+=11;self.s.tick();self.update()
        self.assertIsNone(self.s.returning);self.assertEqual(len(self.sent),1)
    def test_stale_link_blocks_movement(self):
        self.now+=3
        with self.assertRaises(ValueError):self.s.navigate(point=self.s.initial,confirmed=True)
    def test_map_mismatch_blocks_initial_and_navigation(self):
        self.update(map_matches=False)
        with self.assertRaises(ValueError):self.s.set_initial(self.s.initial)
        with self.assertRaises(ValueError):self.s.navigate(point=self.s.initial,confirmed=True)
    def test_files_unverified_blocks_navigation(self):
        self.update(map_files_verified=False)
        with self.assertRaises(ValueError):self.s.navigate(point=self.s.initial,confirmed=True)
    def test_operator_confirmation_required(self):
        with self.assertRaises(ValueError):self.s.return_home(False)
    def test_map_switch_during_return_rejected(self):
        self.s.return_home(True)
        with self.assertRaises(ValueError):self.s.choose_map('other',local_map())
    def test_stop_waits_for_cancellation_then_only_stop(self):
        self.s.finish_navigation();self.assertEqual(self.sent[-1]['op'],'cancel')
        self.ack();self.update();self.assertEqual(self.sent[-1]['op'],'stop_navigation')
        self.assertNotIn('goal',[p['op'] for p in self.sent])
    def test_initial_point_only_committed_after_ack(self):
        self.s.initial=None;self.s.initial_ready=False;p=dict(x=2,y=3,yaw=.5)
        self.s.set_initial(p);self.assertIsNone(self.s.initial)
        self.ack();self.assertEqual(self.s.initial,p)
    def test_inflight_goal_prevents_return_race(self):
        self.s.navigate(point=self.s.initial,confirmed=True)
        with self.assertRaises(ValueError):self.s.return_home(True)
    def test_initial_waits_for_tf_after_publication(self):
        self.s.set_initial(dict(x=2,y=2,yaw=0));req=self.sent[-1]
        self.s.receive(dict(type='reply',epoch='epoch',id=req['id'],ok=True,initial_sent_ns=1796820000000000000,initial_tf_sequence=10))
        self.assertFalse(self.s.initial_ready)
        self.update(pose_stamp_ns=11000000000000,pose_sequence=10);self.assertFalse(self.s.initial_ready)
        self.update(pose_stamp_ns=11001000000000,pose_sequence=11);self.assertTrue(self.s.initial_ready)
    def test_cancel_remains_available_when_state_stale(self):
        self.now+=3;self.s.cancel();self.assertEqual(self.sent[-1]['op'],'cancel')


class RouteTests(unittest.TestCase):
    def test_route_roundtrip_and_same_map(self):
        m=local_map();points=[dict(x=1,y=1,yaw=.2),dict(x=2,y=1,yaw=-.5)]
        doc=json.loads(json.dumps(route_document('room',m['descriptor'],points)))
        self.assertEqual(check_route(doc,'room',m),points)
    def test_changed_map_rejected(self):
        m=local_map();doc=route_document('room',m['descriptor'],[dict(x=1,y=1,yaw=0)])
        changed=copy.deepcopy(m);changed['descriptor']['occupancy_sha256']='0'*64
        with self.assertRaises(ValueError):check_route(doc,'room',changed)
    def test_obstacle_and_outside_rejected(self):
        m=local_map();m['data'][22]=100
        for p in [dict(x=1.1,y=1.1,yaw=0),dict(x=50,y=1,yaw=0)]:
            with self.assertRaises(ValueError):check_route(route_document('room',m['descriptor'],[p]),'room',m)


class CloudTests(unittest.TestCase):
    def cloud(self,endian='<'):
        data=b''
        for row in range(2):
            for col in range(3):data+=struct.pack(endian+'fffI',col,row,col+row,0)
            data+=b'padding!'
        return NS(width=3,height=2,point_step=16,row_step=56,is_bigendian=endian=='>',data=data,
                  fields=[NS(name=k,offset=i*4,datatype=7,count=1) for i,k in enumerate('xyz')])
    def test_padded_organized_and_endian(self):
        for endian in ['<','>']:
            points=sample_xyz(self.cloud(endian));self.assertEqual(points.shape,(6,3));np.testing.assert_equal(points[-1],[2,1,3])
    def test_truncated_buffer_rejected(self):
        c=self.cloud();c.data=c.data[:-1]
        with self.assertRaises(ValueError):sample_xyz(c)
    def test_encoding_preserves_xyz(self):
        xyz=sample_xyz(self.cloud());np.testing.assert_equal(decode_cloud(dict(count=6,xyz=encode_cloud(xyz))),xyz)
    def test_decompression_size_is_bounded(self):
        data=base64.b64encode(zlib.compress(b'x'*1000000)).decode()
        with self.assertRaises(ValueError):decode_cloud(dict(count=2,xyz=data))
    def test_rotation_and_translation(self):
        t=NS(rotation=NS(x=0,y=0,z=math.sqrt(.5),w=math.sqrt(.5)),translation=NS(x=10,y=0,z=0))
        np.testing.assert_allclose(transform_xyz(np.array([[1,0,2]]),t),[[10,1,2]],atol=1e-6)


class ProtocolTests(unittest.TestCase):
    def test_no_starting_factory_services_or_mapping(self):
        self.assertFalse({'start_lidar','start_navigation'}&COMMANDS)
    def test_fragmented_transport(self):
        packet=encode_frame({'type':'test','epoch':'e'});d=Decoder();result=[]
        for byte in packet:result.extend(d.feed(bytes([byte])))
        self.assertEqual(result,[{'type':'test','epoch':'e'}])
    def test_original_launch_identification(self):
        self.assertTrue(launch_matches(['/usr/bin/python3','/opt/ros/foxy/bin/ros2','launch','hdl_localization','lite_localization.launch.py']))
        self.assertFalse(launch_matches(['/opt/ros/foxy/bin/ros2','launch','unrelated','something.launch.py']))
    def test_bootstrap_payload_compiles_without_running(self):
        import shlex,ast
        root=Path(__file__).resolve().parents[1]/'backend';shell=bootstrap_command(root,'ysc@10.119.1.171')
        code=shlex.split(shell)[-1];compile(code,'<bootstrap>','exec')
        self.assertNotIn('start_navigation',COMMANDS)


class WidgetTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
        from PyQt5.QtWidgets import QApplication
        cls.app=QApplication.instance() or QApplication([])
    def test_navigation_starts_offline_without_factory_start_buttons(self):
        from ui.window import ConsoleWindow
        from PyQt5.QtWidgets import QPushButton
        w=ConsoleWindow();self.assertIsNone(w.link.process)
        texts=[b.text() for b in w.findChildren(QPushButton)]
        self.assertNotIn('启动原厂雷达',texts);self.assertNotIn('启动原厂导航',texts)
        self.assertFalse(w.execute_button.isEnabled());self.assertFalse(w.home_button.isEnabled())
        w.timer.stop();w.close()
    def test_demo_never_connects_real_video(self):
        from ui.window import ConsoleWindow
        from PyQt5.QtTest import QTest
        w=ConsoleWindow(demo=True);QTest.qWait(650)
        self.assertFalse(w.video.start_button.isEnabled())
        self.assertEqual(w.video.clients,{})
        self.assertIsNone(w.video.ssh)
        w.timer.stop();w.close()
    def test_navigation_status_distinguishes_ndt_loss_from_nav2_and_transport(self):
        from ui.window import ConsoleWindow

        window = ConsoleWindow(demo=True)
        window.timer.stop()
        window.demo = False
        session = window.session
        session.hello('fixture')
        session.selected = ('room', local_map())
        now = 100.0
        session.clock = lambda: now
        state = dict(type='state', epoch='fixture', selected_map='room',
                     map_files_verified=True, map_matches=True, factory_runtime=True,
                     navigation_runtime={'idle': False}, navigation_active=True, action_ready=True,
                     initialpose_ready=True, time_synchronized=True, pose={'x': 1, 'y': 1, 'yaw': 0},
                     localization={'ready': True, 'reason': '原厂 NDT 定位已确认'})
        session.initial = state['pose']
        session.initial_ready = True
        window.operator.setChecked(True)

        def update(**changes):
            state.update(changes)
            session.receive(dict(state))
            window.refresh()

        try:
            with patch.object(window, 'log') as log:
                update()
                self.assertTrue(window.execute_button.isEnabled())
                self.assertEqual(window.ndt_status.text(), 'NDT 定位已确认')

                reason = '等待原厂 NDT 匹配状态'
                update(localization={'ready': False, 'reason': reason})
                self.assertEqual(window.nav_status.text(), '导航进程已加载')
                self.assertEqual(window.ndt_status.text(), 'NDT 等待定位确认')
                self.assertEqual(window.ndt_status.toolTip(), reason)
                self.assertIn(reason, window.pose_state.text())
                self.assertFalse(window.execute_button.isEnabled())
                self.assertIn(reason, log.call_args.args[0])
                log.reset_mock()
                window.refresh()
                log.assert_not_called()

                update(localization={'ready': True}, action_ready=False)
                self.assertEqual(window.nav_status.text(), '导航进程已加载')
                self.assertEqual(window.ndt_status.text(), 'NDT 定位已确认')
                self.assertIn('NavigateToPose 不可用', window.nav_status.toolTip())
                self.assertFalse(window.execute_button.isEnabled())

                now += 2.1
                window.refresh()
                self.assertIn('等待状态更新', window.nav_status.text())
                self.assertIn('等待状态更新', window.ndt_status.text())
                self.assertIn('等待实时定位状态', window.pose_state.text())
                self.assertFalse(window.execute_button.isEnabled())
        finally:
            window.demo = True
            window.close()
    def test_map_projection_inverse_and_selection(self):
        from ui.canvas import MapCanvas
        from PyQt5.QtCore import QPointF
        c=MapCanvas();c.resize(800,600);c.center=np.array([5.,4.]);c.scale=20
        point=np.array([2.,3.]);screen=c.project(point)[0]
        np.testing.assert_allclose(c.unproject(QPointF(*screen)),point)
        c.close()

if __name__=='__main__':unittest.main()
