import math
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
import numpy as np
from PyQt5.QtCore import Qt,QPointF,QEvent
from PyQt5.QtGui import QMouseEvent
from PyQt5.QtWidgets import QApplication
from ui.canvas import MapCanvas
from ui.cloud_view import basis,companion,read_cloud,render
from ui.window import ConsoleWindow


class SpatialViewer(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app=QApplication.instance() or QApplication([])

    def setUp(self):
        self.canvas=MapCanvas()
        self.canvas.resize(600,480)
        self.addCleanup(self.canvas.close)

    def test_native_pcd_and_split_directory(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder)
            (root/'input').mkdir()
            path=root/'input/a.pcd'
            header=b'FIELDS intensity z x y\nTYPE F F F F\nSIZE 4 4 4 4\nWIDTH 2\nHEIGHT 1\nPOINTS 2\nDATA binary\n'
            raw=header+np.asarray([[0,3,1,2],[9,6,4,5]],dtype='<f4').tobytes()
            path.write_bytes(raw)
            self.assertEqual(companion(root/'output/a.yaml'),path)
            pts,count=read_cloud(path)
            self.assertEqual(count,2)
            np.testing.assert_array_equal(pts,[[1,2,3],[4,5,6]])
            self.assertEqual(path.read_bytes(),raw)
            path.write_bytes(raw[:-1])
            with self.assertRaises(ValueError):read_cloud(path)

    def test_depth_and_upper_cut(self):
        xyz=np.array([[0,0,-1],[0,0,1]],dtype=np.float32)
        def colour(points,z=None):
            img=render(points,(0,0,0),basis(0,0),10,80,80,np.array([[-1,-1,-1],[1,1,1]]),z)
            return img.pixelColor(40,40).getRgb()
        self.assertEqual(colour(xyz),colour(xyz[::-1]))
        self.assertEqual(colour(xyz),colour(xyz[1:]))
        self.assertEqual(colour(xyz,0),colour(xyz[:1]))
        self.assertNotEqual(colour(xyz),colour(xyz,0))

    def test_preset_geometry(self):
        c=self.canvas
        c.set_3d(True)
        for preset,axis in [('俯视',2),('正视',1),('侧视',0)]:
            c.preset(preset)
            delta=c.project(np.eye(3))-c.project(np.zeros(3))
            self.assertAlmostEqual(np.linalg.norm(delta[axis]),0)
            self.assertEqual(np.linalg.matrix_rank(delta),2)

    def test_pan_in_vertical_plane(self):
        c=self.canvas
        c.set_3d(True)
        point=np.array([1.,3.,4.])
        for preset in ('正视','立体','侧视','俯视'):
            c.preset(preset)
            start=c.project(point)
            c.move_camera(50,-22)
            np.testing.assert_allclose(c.project(point)-start,[[50,-22]],atol=1e-6)

    def test_orbit_cannot_send_point(self):
        c=self.canvas
        c.set_3d(True)
        picked=[]
        c.pointPicked.connect(picked.append)
        start=(c.camera_pitch,c.camera_yaw)
        for event,pos,buttons in [(QEvent.MouseButtonPress,(100,90),Qt.LeftButton),
                                  (QEvent.MouseMove,(170,120),Qt.LeftButton),
                                  (QEvent.MouseButtonRelease,(170,120),Qt.NoButton)]:
            self.app.sendEvent(c,QMouseEvent(event,QPointF(*pos),Qt.LeftButton,buttons,Qt.NoModifier))
        self.assertTrue(all(a!=b for a,b in zip(start,(c.camera_pitch,c.camera_yaw))))
        self.assertEqual(picked,[])

    def test_display_cache_and_session_reset(self):
        c=self.canvas
        c.set_context('mapping')
        pts=np.array([[0,0,0],[3,2,2]],dtype=np.float32)
        c.set_saved(Path('map.pcd'),pts,2)
        c.grab()
        old=c.cache_image
        c.grab()
        self.assertIs(c.cache_image,old)
        c.upper=50
        c.grab()
        self.assertIsNot(c.cache_image,old)
        c.set_context('navigation')
        self.assertIsNone(c.saved)
        self.assertFalse(c.tilted)

    def test_old_load_ignored_and_2d_edit_preserves_zoom(self):
        w=ConsoleWindow(demo=True)
        self.addCleanup(w.close)
        w.timer.stop()
        w.canvas.scale=77
        w.edit_mode('pan')
        self.assertEqual(w.canvas.scale,77)
        with patch('ui.window.QThreadPool') as pool:
            w.load_cloud(Path('old.pcd'),True)
            task=pool.globalInstance.return_value.start.call_args.args[0]
            w.reset_cloud()
            task.signals.result.emit((np.ones((2,3)),2))
        self.assertIsNone(w.canvas.saved)
