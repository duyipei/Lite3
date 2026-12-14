"""Factory trajectory display contracts; no ROS publishers or robot commands."""
import os
import unittest
from types import SimpleNamespace as NS
os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
import numpy as np
from PyQt5.QtWidgets import QApplication
from ui.backend.console_cloud import mapping_trace_packet,decode_cloud,MAX_TRACE_POINTS
from ui.canvas import MapCanvas


def path_message(count=3,start=10):
    poses=[]
    for i in range(count):
        position=NS(x=float(i),y=float(i%3),z=.7)
        poses.append(NS(header=NS(frame_id='camera_init',stamp=NS(sec=start+i,nanosec=0)),
                        pose=NS(position=position,orientation=NS(x=0.,y=0.,z=0.,w=1.))))
    return NS(header=NS(frame_id='/camera_init',stamp=NS(sec=1,nanosec=0)),poses=poses)


class MappingTraceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.app=QApplication.instance() or QApplication([])

    def test_uses_latest_measurement_time_instead_of_static_path_header(self):
        message=path_message();packet=mapping_trace_packet(message)
        self.assertEqual(packet['stamp_ns'],12_000_000_000)
        self.assertEqual(packet['frame'],'camera_init')
        self.assertEqual(packet['session_id'],'camera_init:10000000000')
        np.testing.assert_allclose(decode_cloud(packet)[-1],[2,2,.7])
        self.assertAlmostEqual(packet['pose']['yaw'],0.)

    def test_startup_displacement_uses_first_three_seconds(self):
        msg=path_message(60)
        for i,p in enumerate(msg.poses):
            p.header.stamp.sec=10+i//10
            p.header.stamp.nanosec=(i%10)*100000000
            p.pose.position.x=0.02 if i<31 else 3.
            p.pose.position.y=0.
        self.assertAlmostEqual(mapping_trace_packet(msg)['startup_shift_m'],0.)
        msg.poses[5].pose.position.x=.4
        self.assertAlmostEqual(mapping_trace_packet(msg)['startup_shift_m'],.38)
        del msg.poses[2:12]
        self.assertIsNone(mapping_trace_packet(msg)['startup_shift_m'])

    def test_long_path_is_bounded_and_keeps_start_and_latest(self):
        packet=mapping_trace_packet(path_message(6000))
        self.assertEqual(packet['count'],MAX_TRACE_POINTS)
        points=decode_cloud(packet)
        np.testing.assert_allclose(points[[0,-1],0],[0,5999])
        self.assertEqual(packet['source_count'],6000)

    def test_invalid_positions_frames_timestamps_and_orientation_are_rejected(self):
        cases=[]
        message=path_message();message.poses[-1].pose.position.x=float('nan');cases.append(message)
        message=path_message();message.poses[-1].pose.orientation.w=0.;cases.append(message)
        message=path_message();message.poses[-1].header.frame_id='map';cases.append(message)
        message=path_message();message.poses[-1].header.stamp.sec=0;cases.append(message)
        message=path_message();message.poses=[];cases.append(message)
        for message in cases:
            with self.assertRaises(ValueError):mapping_trace_packet(message)

    def test_session_change_discards_previous_cloud_and_reordered_trace_is_ignored(self):
        canvas=MapCanvas()
        try:
            packet=mapping_trace_packet(path_message());canvas.receive_mapping_trace(packet)
            canvas.cloud('mapping',np.array([[0,0,0]],dtype=float),'camera_init')
            canvas.path=[[7,8],[9,10]]  # Navigation plan is independent.
            old=dict(packet,stamp_ns=packet['stamp_ns']-1)
            canvas.receive_mapping_trace(old)
            self.assertEqual(canvas.mapping_trace['stamp_ns'],packet['stamp_ns'])
            canvas.receive_mapping_trace(mapping_trace_packet(path_message(start=20)))
            self.assertIsNone(canvas.history);self.assertNotIn('mapping',canvas.clouds)
            self.assertEqual(canvas.path,[[7,8],[9,10]])
        finally:canvas.close()

    def test_gap_with_same_trace_retains_history(self):
        canvas=MapCanvas()
        try:
            canvas.receive_mapping_trace(mapping_trace_packet(path_message()))
            pts=np.array([[0,0,0]],dtype=float)
            canvas.cloud('mapping',pts,'camera_init')
            canvas.clouds['mapping']=(pts,-10,'camera_init')
            canvas.cloud('mapping',pts+1,'camera_init')
            np.testing.assert_allclose(canvas.history,[[0,0,0],[1,1,1]])
        finally:canvas.close()

    def test_route_is_visible_in_2d_and_3d_but_hidden_for_wrong_cloud_frame(self):
        canvas=MapCanvas();canvas.resize(640,480);canvas.set_context('mapping')
        message=path_message()
        for p,(x,y) in zip(message.poses,[(0,0),(2,0),(2,2)]):p.pose.position.x=x;p.pose.position.y=y
        packet=mapping_trace_packet(message);canvas.receive_mapping_trace(packet)
        canvas.center=np.array([1.,1.]);canvas.scale=80.

        def yellow_near_line():
            point=canvas.project([[1.,0.,.7]])[0];image=canvas.grab().toImage()
            x,y=map(int,point)
            return any((lambda c:c.red()>220 and 160<c.green()<235 and c.blue()<150)(image.pixelColor(i,j))
                       for i in range(x-3,x+4) for j in range(y-3,y+4))
        try:
            for tilted in (False,True):
                canvas.tilted=tilted;self.assertTrue(yellow_near_line())
            canvas.cloud('mapping',np.zeros((0,3)),'different_frame')
            self.assertFalse(yellow_near_line())
            self.assertIn('坐标系不一致',canvas.mapping_trace_status())
            canvas.clouds.clear();canvas.show_mapping_trace=False
            self.assertFalse(yellow_near_line())
        finally:canvas.close()

    def test_bad_pose_does_not_replace_existing_valid_trace(self):
        canvas=MapCanvas()
        try:
            packet=mapping_trace_packet(path_message());canvas.receive_mapping_trace(packet)
            bad=dict(packet,pose=dict(packet['pose'],x=100.))
            with self.assertRaises(ValueError):canvas.receive_mapping_trace(bad)
            self.assertEqual(canvas.mapping_trace['pose'],packet['pose'])
        finally:canvas.close()


if __name__=='__main__':unittest.main()
