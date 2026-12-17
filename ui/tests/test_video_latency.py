"""A disconnected video must not keep reporting its last live FPS."""
import os
import time
import unittest
from unittest.mock import Mock,patch

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
from PyQt5.QtWidgets import QApplication
from PyQt5.QtGui import QImage
from ui.video import VideoTile,VisionPanel


class VideoLatencyTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def test_disconnected_video_clears_picture_and_current_fps(self):
        tile = VideoTile('test')
        image = QImage(64, 36, QImage.Format_RGB32)
        image.fill(0)
        now = time.monotonic()
        packet = dict(decoded_image=image, width=64, height=36,
                      age_seconds=.01, received_monotonic=now,
                      inference_fps=30., gpu_ms=10., run_id='test', sequence=1)
        try:
            self.assertTrue(tile.accept(packet))
            tile.paint_times.extend([int((now-.04)*1e9), int(now*1e9)])
            self.assertTrue(tile.report()['fresh'])
            self.assertGreater(tile.report()['viewer_fps'], 0.)
            tile.last = now-1.
            tile.clear_if_stale('断开')
            self.assertIsNone(tile.frame)
            self.assertEqual(tile.image.text(), '断开')
            self.assertFalse(tile.report()['fresh'])
            self.assertEqual(tile.report()['viewer_fps'], 0.)
        finally:
            tile.close()

    def test_live_tunnel_with_a_dead_detector_triggers_owned_service_recovery(self):
        panel=VisionPanel(lambda:'ysc@10.119.1.171',lambda:'')
        client=Mock();client.last_ai=client.last_event=0.;client.take_latest.return_value=None
        panel.clients={'annotated':client};panel.ssh=Mock();panel.ssh.poll.return_value=None
        panel.want_stream=True;panel.annotated.last=time.monotonic()-4;panel.last_health_attempt=time.monotonic()-20
        try:
            with patch.object(panel,'manage') as manage:
                panel.tick();manage.assert_called_once_with('ensure')
                manage.reset_mock();panel.want_stream=False;panel.last_health_attempt-=20;panel.tick()
                manage.assert_not_called()
        finally:panel.shutdown();panel.close()

    def test_failed_tunnel_retries_but_an_explicit_stop_does_not(self):
        panel=VisionPanel(lambda:'ysc@10.119.1.171',lambda:'')
        try:
            panel.want_stream=True;panel.schedule_retry();self.assertIsNotNone(panel.retry_due)
            panel.retry_due=time.monotonic()-1
            with patch.object(panel,'connect_streams') as connect:panel.tick();connect.assert_called_once()
            panel.want_stream=False;panel.retry_due=None;panel.schedule_retry();self.assertIsNone(panel.retry_due)
        finally:panel.shutdown();panel.close()
