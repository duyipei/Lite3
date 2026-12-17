import os,time,unittest
from unittest.mock import patch,Mock
os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
from PyQt5.QtWidgets import QApplication
from PyQt5.QtGui import QImage
from ui.video_stream import LatestDecodedClient,key,matched,valid_result
from ui.video import VideoTile
from ui.tests.test_live_battery import capture
from ui.battery import BatteryLink
from ui.backend.console_battery import BatteryPcapDecoder


class Offline(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.app=QApplication.instance() or QApplication([])

    def setUp(self):
        self.f=dict(sequence=19,source_ns=100,camera_id='w',stream_id='x',width=160,height=90,
                    received_monotonic=1.,age_seconds=.02)
        self.d=dict(self.f,generated_mono_ns=1000100,arrived=1.04,fps=20.,timings={'gpu_ms':2.},
                    detections=[dict(class_name='person',confidence=.6,bbox_xyxy=[40,30,120,60])])

    def test_exact_match(self):
        self.assertTrue(valid_result(self.d))
        self.assertTrue(matched(self.f,self.d,1.1))
        for k in key(self.f):
            self.assertIsNotNone(k)
        for k in ('sequence','camera_id','stream_id','source_ns','width','height'):
            self.assertFalse(matched(self.f,dict(self.d,**{k:None}),1.1))
        self.assertFalse(matched(self.f,self.d,1.31))
        self.assertFalse(valid_result(dict(self.d,detections=[{}])))

    def test_frame_without_ai(self):
        c=LatestDecodedClient(0)
        with patch('ui.video_stream.time.monotonic',return_value=1.1):
            c.frames.append(self.f.copy())
            self.assertIsNone(c.take_latest())
        with patch('ui.video_stream.time.monotonic',return_value=1.25):
            self.assertEqual(c.take_latest()['detections'],[])
            c.frames.append(self.f.copy())
            c.results[key(self.f)]=self.d
            self.assertEqual(c.take_latest()['detections'],self.d['detections'])

    def test_draw_on_scaled_pixmap_in_centered_label(self):
        t=VideoTile('test')
        t.image.setFixedSize(320,240)
        img=QImage(160,90,QImage.Format_RGB32)
        img.fill(0)
        packet=dict(self.f,received_monotonic=time.monotonic(),run_id='x',decoded_image=img,
                    detections=self.d['detections'],gpu_ms=1,inference_fps=20)
        self.assertTrue(t.accept(packet))
        pix=t.image.pixmap().toImage()
        self.assertEqual((pix.width(),pix.height()),(320,180))
        self.assertEqual(pix.pixelColor(80,80).name(),'#43ffae')
        self.assertEqual(img.pixelColor(40,40).name(),'#000000')
        packet['received_monotonic']-=.4
        t.clear_if_stale()
        self.assertEqual(t.image.pixmap().toImage().pixelColor(80,80).name(),'#000000')
        t.close()

    def test_battery_long_running_no_time_based_restart(self):
        link=BatteryLink(clock=lambda:self.now)
        self.now=100.
        link.active=True
        link.parser=BatteryPcapDecoder()
        link.process=pr=Mock()
        link.header=bytearray()
        link.started=94.
        for i in range(141):
            self.now=100.+i
            v=84 if i<101 else 83
            pr.readAllStandardOutput.return_value=(b'L3BAT1 200.0\n'+capture(v) if not i else capture(v,200+i)[24:])
            link._read(pr)
            self.assertEqual(link.snapshot()['battery_percent'],v)
            self.assertFalse(link.retry.isActive())
        self.now+=2
        self.assertTrue(link.snapshot()['fresh'])
        self.now+=1.1
        self.assertFalse(link.snapshot()['fresh'])
        pr.readAllStandardOutput.return_value=capture(45,340.05)[24:]
        link._read(pr)
        self.assertFalse(link.snapshot()['fresh'])
        link._finished(pr,1)
        self.assertEqual(link.snapshot()['last_battery_percent'],83)
        self.assertFalse(link.snapshot()['connected'])
        link.process=Mock()
        link.remote_epoch=None
        link.parser=BatteryPcapDecoder()
        link.process.readAllStandardOutput.return_value=b'L3BAT1 345\n'+capture(82,345)
        link._read(link.process)
        self.assertEqual(link.snapshot()['battery_percent'],82)
        link._read(pr)
        self.assertEqual(link.snapshot()['battery_percent'],82)
        link.process=None
        link.stop()

    def test_udp_badge_ignores_alternating_ros_and_preserves_history(self):
        from ui.window import ConsoleWindow
        w=ConsoleWindow(demo=True)
        w.timer.stop()
        try:
            w.demo=False
            with patch.object(w.battery,'snapshot',return_value={'battery_percent':84,'connected':True}):
                for pct in (39,None,90):
                    w.session.state['battery_percent']=pct
                    w.refresh()
                    self.assertEqual(w.battery_status.text(),'电量 84%')
            with patch.object(w.battery,'snapshot',return_value={'last_battery_percent':84,'connected':False}):
                w.refresh()
                self.assertEqual(w.battery_status.text(),'电量 84%')
                self.assertEqual(w.battery_hint.text(),'离线')
        finally:
            w.demo=True
            w.close()

    def test_no_duplicate_start_and_clock_jump(self):
        link=BatteryLink()
        with patch.object(link,'_connect') as connect:
            link.start('fixture')
            link.start('fixture')
            connect.assert_called_once()
        link.process=pr=Mock()
        link.header=bytearray()
        link.parser=BatteryPcapDecoder()
        pr.readAllStandardOutput.return_value=b'L3BAT1 50\n'+capture(84,50)
        link._read(pr)
        pr.readAllStandardOutput.return_value=capture(3,500)[24:]
        with patch.object(link,'_terminate') as terminate:
            link._read(pr)
            terminate.assert_called_once()
        self.assertEqual(link.snapshot()['last_battery_percent'],84)
        link.process=None
        link.stop()
