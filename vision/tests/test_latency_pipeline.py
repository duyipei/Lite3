import sys,time,threading,unittest
from unittest.mock import patch
from pathlib import Path
import cv2,numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from publication_worker import LatestPublicationWorker
from jpeg_worker import LatestJpegWorker
from latest_http import SnapshotStore
from camera_adapter import Frame
from settings import read_config
from yolo_processing import ReusedPreprocessor,preprocess
from latest_http import SnapshotServer
from preview_client import SnapshotClient


class LatencyPipelineTests(unittest.TestCase):
    def test_keep_alive_survives_a_scheduler_pause_between_frames(self):
        import http.client
        store=SnapshotStore();server=SnapshotServer(store,port=0)
        connection=http.client.HTTPConnection('127.0.0.1',server.server.server_address[1],timeout=1)
        try:
            connection.request('GET','/clock');response=connection.getresponse();response.read()
            self.assertEqual(response.status,200)
            time.sleep(.55)
            connection.request('GET','/clock');response=connection.getresponse();response.read()
            self.assertEqual(response.status,200)
        finally:connection.close();server.close()

    def test_slow_clock_probe_cannot_block_video_receive(self):
        store=SnapshotStore(max_age=1);server=SnapshotServer(store,port=0)
        release=threading.Event();jpeg=cv2.imencode('.jpg',np.zeros((36,64,3),np.uint8))[1].tobytes()
        client=SnapshotClient(server.server.server_address[1],max_age=1)
        try:
            store.update(jpeg,dict(sequence=1,width=64,height=36,fps=30),time.monotonic())
            with patch.object(client,'_clock_probe',side_effect=lambda:release.wait(2)):
                client.start();deadline=time.monotonic()+.6;packet=None
                while time.monotonic()<deadline and packet is None:
                    packet=client.take_latest();time.sleep(.005)
                self.assertIsNotNone(packet)
                self.assertEqual(packet['sequence'],1)
                release.set();client.close()
        finally:release.set();client.close();server.close()

    def test_reused_letterbox_is_exact_and_resets_for_different_shapes(self):
        rng=np.random.RandomState(42);reused=ReusedPreprocessor()
        for h,w in [(720,1280),(427,1280),(640,640),(333,221),(720,1280)]:
            image=rng.randint(0,256,(h,w,3),dtype=np.uint8)
            expected,transform=preprocess(image);actual,t=reused(image)
            np.testing.assert_array_equal(actual,expected);self.assertEqual(t,transform)
            pointer=actual.ctypes.data;reused(image);self.assertEqual(reused.tensor.ctypes.data,pointer)
    def test_slow_publication_only_retains_the_newest_pending_result(self):
        entered=threading.Event();release=threading.Event();seen=[]
        def callback(result,jpeg):
            entered.set();release.wait(2);seen.append(result['sequence'])
        worker=LatestPublicationWorker(callback)
        try:
            worker.submit({'sequence':0},b'jpeg');self.assertTrue(entered.wait(1))
            for i in range(1,1001):worker.submit({'sequence':i},b'jpeg')
            release.set();end=time.monotonic()+2
            while time.monotonic()<end and 1000 not in seen:time.sleep(.005)
            self.assertEqual(seen,[0,1000]);self.assertGreater(worker.status()['dropped_pending_frames'],900)
            self.assertEqual(worker.status()['errors'],0)
        finally:release.set();worker.close()
        self.assertFalse(worker.thread.is_alive())

    def test_unrequested_raw_jpeg_is_not_encoded(self):
        cfg=read_config();cfg['encode_raw_preview']=False;store=SnapshotStore();worker=LatestJpegWorker(cfg,store)
        try:
            image=np.zeros((72,128,3),np.uint8)
            worker.submit(Frame(image,1,time.monotonic(),time.time_ns()),[],{'gpu_ms':1.,'detection_ms':2.},30,'test',time.monotonic())
            end=time.monotonic()+2
            while time.monotonic()<end and store.get() is None:time.sleep(.005)
            sample=store.get();self.assertIsNotNone(sample);self.assertIsNone(store.get(raw=True))
            self.assertIn('draw_ms',sample[1]['timings']);self.assertIn('encode_ms',sample[1]['timings'])
            self.assertEqual(cv2.imdecode(np.frombuffer(sample[0],np.uint8),cv2.IMREAD_COLOR).shape,image.shape)
        finally:worker.close()

    def test_expensive_statistics_do_not_hold_the_frame_submission_lock(self):
        cfg=read_config();worker=LatestJpegWorker(cfg,SnapshotStore());entered=threading.Event()
        original=np.percentile;thread=None
        def slow(*args,**kwargs):
            entered.set();time.sleep(.1);return original(*args,**kwargs)
        try:
            worker.samples={'draw_ms':[1.,2.,3.]};worker.percentile_ns=0
            with patch('jpeg_worker.np.percentile',side_effect=slow):
                thread=threading.Thread(target=worker.status);thread.start();self.assertTrue(entered.wait(1))
                start=time.monotonic_ns()
                worker.submit(Frame(np.zeros((72,128,3),np.uint8),1,time.monotonic(),time.time_ns()),[],{'gpu_ms':1.,'detection_ms':2.},30,'test',time.monotonic())
                self.assertLess((time.monotonic_ns()-start)/1e9,.1)
                thread.join(timeout=3);self.assertFalse(thread.is_alive())
        finally:
            if thread is not None:thread.join(timeout=3)
            worker.close()


if __name__=='__main__':unittest.main()
