"""Offline relay-clock tests. Never start network or decoding workers."""
import os
import unittest
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from unittest.mock import patch

from ui.video_stream import LatestDecodedClient, RESULT_LIMIT


class OverlayHold(unittest.TestCase):
    def setUp(self):
        self.client = LatestDecodedClient(0)
        self.now = 10.
        timer = patch('ui.video_stream.time.monotonic', side_effect=lambda: self.now)
        timer.start()
        self.addCleanup(timer.stop)

    def meta(self, ms, stream='one'):
        return dict(camera_id='wide', stream_id=stream, sequence=ms+1,
                    source_ns=7000000000000+ms*1000000, width=1280, height=720)

    def result(self, ms, label='A', stream='one', run='ai'):
        m = self.meta(ms, stream)
        m.update(generated_mono_ns=m['source_ns']+130000000, run_id=run,
                 fps=10., timings={'gpu_ms':10.}, detections=[] if not label else
                 [dict(class_name=label, confidence=.8, bbox_xyxy=[10,20,40,60])])
        self.client.receive_result(m)

    def frame(self, ms, stream='one'):
        self.client.frames.append(dict(self.meta(ms, stream),
                                       received_monotonic=self.now-.201, age_seconds=.01))
        packet = self.client.take_latest()
        self.assertIsNotNone(packet)
        return [d['class_name'] for d in packet['detections']]

    def cadence(self, fps):
        for i in range(30):
            ms = round(1000*i/30)
            self.now = 10 + ms/1000
            if i == 0 or int(i*fps/30) != int((i-1)*fps/30):
                self.result(ms)
            self.assertEqual(self.frame(ms), ['A'])
        stats = self.client.overlay_report()
        self.assertEqual((stats['new_matches'],stats['reused'],stats['unmatched']),
                         (fps,30-fps,0))
        self.assertLessEqual(stats['max_delta_ms'], 100)
        self.assertAlmostEqual(stats['result_hz'],fps,delta=.6)

    def test_30_10(self):
        self.cadence(10)

    def test_30_14(self):
        self.cadence(14)

    def test_empty_waits_for_video_and_never_rolls_back(self):
        self.result(0)
        self.result(100, '')
        self.assertEqual(self.frame(33), ['A'])
        self.assertEqual(self.frame(100), [])
        self.result(66)
        self.result(100, 'duplicate')
        self.assertEqual(self.frame(133), [])
        self.assertEqual(self.client.duplicates, 1)

    def test_late_arrival_nearest_and_future_rejection(self):
        self.assertEqual(self.frame(0), [])
        self.result(0)
        self.result(100, 'B')
        self.assertEqual(self.frame(33), ['A'])
        self.result(66, 'C')
        self.assertEqual(self.frame(99), ['C'])
        self.assertEqual(self.frame(100), ['B'])
        self.assertEqual(self.frame(133), ['B'])

    def test_window_and_duplicate_age(self):
        self.result(0)
        self.assertEqual(self.frame(150), ['A'])
        self.assertEqual(self.frame(151), [])
        self.result(200)
        self.now += .29
        self.result(200)
        self.now += .02
        self.assertEqual(self.frame(233), [])
        self.assertEqual(self.client.overlay_report()['expired'], 2)

    def test_stream_and_service_reconnect(self):
        self.result(0)
        self.assertEqual(self.frame(0), ['A'])
        self.assertEqual(self.frame(33, 'two'), [])
        self.result(33, 'B', 'two')
        self.assertEqual(self.frame(66, 'two'), ['B'])
        with self.client.lock:
            self.client._reset_results()
        self.result(33, 'B', 'two')
        self.assertEqual(self.frame(99, 'two'), [])
        self.result(100, 'C', 'two', run='next')
        self.assertEqual(self.frame(133, 'two'), ['C'])
        self.result(66, 'retired', 'two', run='ai')
        self.assertEqual(self.frame(166, 'two'), ['C'])

    def test_stalled_picture_clears_boxes_without_clearing_video(self):
        from PyQt5.QtWidgets import QApplication
        from PyQt5.QtGui import QImage
        from ui.video import VideoTile
        app = QApplication.instance() or QApplication([])
        tile = VideoTile('offline')
        try:
            self.result(0)
            frame = self.meta(100)
            img = QImage(1280, 720, QImage.Format_RGB32)
            img.fill(0)
            frame.update(received_monotonic=self.now-.201, age_seconds=.01,
                         decoded_image=img, run_id='one')
            self.client.frames.append(frame)
            self.assertTrue(tile.accept(self.client.take_latest()))
            self.now += .04
            tile.clear_if_stale()
            self.assertTrue(tile.packet['detections'])
            self.now += .02
            tile.clear_if_stale()
            self.assertEqual(tile.packet['detections'], [])
            self.assertIsNotNone(tile.frame)
        finally:
            tile.close()
            app.processEvents()

    def test_no_ai_does_not_block_or_grow_queue(self):
        for i in range(60):
            self.assertEqual(self.frame(i*33), [])
        for i in range(100):
            self.result(2000+i)
        self.assertEqual(len(self.client.results), RESULT_LIMIT)
        self.assertEqual(self.frame(2099), ['A'])

    def test_receipt_counts_are_separate_from_reuse_and_empty(self):
        self.result(0)
        self.frame(0)
        self.frame(33)
        self.now += .1
        self.result(100, '')
        self.frame(100)
        stats = self.client.overlay_report(drain=True)
        self.assertEqual(stats['targets_per_result'], [1,0])
        self.assertAlmostEqual(stats['received_hz'], 10)
        self.assertEqual(stats['received_results'], 2)
        self.assertEqual(stats['reused'], 1)
        self.assertEqual(stats['reasons']['matched_empty_frames'], 1)
        self.assertEqual(stats['source_delta_10ms_bins'], {'0':2,'30':1})
        self.assertEqual(stats['video_stream'], stats['result_stream'])
        self.assertEqual(self.client.overlay_report()['targets_per_result'], [])

    def test_diagnostic_distinguishes_stale_video_from_expired_source(self):
        self.result(0)
        self.client.frames.append(dict(self.meta(0), received_monotonic=self.now-.32,
                                       age_seconds=.01))
        self.assertEqual(self.client.take_latest()['detections'], [])
        self.assertEqual(self.frame(200), [])
        reasons = self.client.overlay_report()['reasons']
        self.assertEqual(reasons['miss_video_age'],1)
        self.assertEqual(reasons['expired_source_window'],1)

    def test_tunnel_waits_for_existing_empty_probe_before_camera_clock(self):
        import socket
        from unittest.mock import MagicMock
        from vision.scripts.ssh_stream import tunnel
        probe = MagicMock()
        probe.recv.return_value = b''
        with patch('vision.scripts.ssh_stream.subprocess.Popen') as child, \
                patch('vision.scripts.ssh_stream.socket.create_connection', return_value=probe) as connect:
            child.return_value.poll.return_value = None
            tunnel('test@localhost', None, 8766)
        connect.assert_called_once()
        probe.shutdown.assert_called_once_with(socket.SHUT_WR)
        probe.recv.assert_called_once_with(1)
        probe.sendall.assert_not_called()
