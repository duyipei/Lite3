import sys,time,threading,unittest
from unittest.mock import patch
from pathlib import Path
import cv2,numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from publication_worker import LatestPublicationWorker
from yolo_processing import ReusedPreprocessor,preprocess
class LatencyPipelineTests(unittest.TestCase):
    def test_reused_letterbox_is_exact_and_resets_for_different_shapes(self):
        rng=np.random.RandomState(42);reused=ReusedPreprocessor()
        for h,w in [(720,1280),(427,1280),(640,640),(333,221),(720,1280)]:
            image=rng.randint(0,256,(h,w,3),dtype=np.uint8)
            expected,transform=preprocess(image);actual,t=reused(image)
            np.testing.assert_array_equal(actual,expected);self.assertEqual(t,transform)
            pointer=actual.ctypes.data;reused(image);self.assertEqual(reused.tensor.ctypes.data,pointer)
    def test_slow_publication_only_retains_the_newest_pending_result(self):
        entered=threading.Event();release=threading.Event();seen=[]
        def callback(result):
            entered.set();release.wait(2);seen.append(result['sequence'])
        worker=LatestPublicationWorker(callback)
        try:
            worker.submit({'sequence':0});self.assertTrue(entered.wait(1))
            for i in range(1,1001):worker.submit({'sequence':i})
            release.set();end=time.monotonic()+2
            while time.monotonic()<end and 1000 not in seen:time.sleep(.005)
            self.assertEqual(seen,[0,1000]);self.assertGreater(worker.status()['dropped_pending_frames'],900)
            self.assertEqual(worker.status()['errors'],0)
        finally:release.set();worker.close()
        self.assertFalse(worker.thread.is_alive())
