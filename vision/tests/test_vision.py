"""Meaningful math, freshness and transport tests; no CUDA/ROS required."""
import json
import http.client
from pathlib import Path
import sys
import threading
import time
import unittest

import cv2
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from camera_adapter import LatestCamera, Frame
from latest_http import SnapshotServer, SnapshotStore
from settings import read_config
from yolo_processing import COCO_NAMES, Letterbox, postprocess, preprocess, annotate
from preview_client import SnapshotClient
from jpeg_worker import LatestJpegWorker


def prediction(rows):
    raw=np.zeros((1,84,8400),np.float32)
    for i,(box,category,score) in enumerate(rows):
        raw[0,:4,i]=box;raw[0,4+category,i]=score
    return raw


class YoloMathTests(unittest.TestCase):
    def test_letterbox_aspect_rgb_and_padding(self):
        image=np.zeros((720,1280,3),np.uint8);image[:]=(10,20,30)
        tensor,t=preprocess(image)
        self.assertEqual(tensor.shape,(1,3,640,640));self.assertEqual((t.left,t.top),(0,140))
        np.testing.assert_allclose(tensor[0,:,200,200],np.array([30,20,10])/255,atol=1e-7)
        np.testing.assert_allclose(tensor[0,:,0,0],114/255,atol=1e-7)
        np.testing.assert_array_equal(tensor,preprocess(image[:,:,::-1],encoding='rgb8')[0])

    def test_odd_dimensions_match_official_rounding(self):
        tensor,t=preprocess(np.zeros((427,1280,3),np.uint8))
        self.assertEqual(tensor.shape,(1,3,640,640));self.assertEqual(t.top,213)

    def test_coordinate_restore_and_clip(self):
        t=Letterbox(1280,720,.5,0,140)
        d=postprocess(prediction([([320,320,800,800],0,.8)]),t)
        np.testing.assert_allclose(d[0]['bbox_xyxy'],[0,0,1280,720])

    def test_class_aware_nms_and_no_objectness(self):
        rows=[([100,100,50,50],0,.9),([101,100,50,50],0,.8),([100,100,50,50],79,.7)]
        d=postprocess(prediction(rows),Letterbox(640,640,1,0,0))
        self.assertEqual([v['class_id'] for v in d],[0,79])
        self.assertEqual(d[1]['class_name'],'toothbrush')
        self.assertAlmostEqual(d[1]['confidence'],.7,places=6)

    def test_all_80_classes_supported_and_max_det(self):
        rows=[([100,100,30,30],i,.9) for i in range(80)]
        d=postprocess(prediction(rows),Letterbox(640,640,1,0,0))
        self.assertEqual(len(d),80);self.assertEqual(len(COCO_NAMES),80)
        self.assertEqual(len(postprocess(prediction(rows),Letterbox(640,640,1,0,0),max_detections=20)),20)

    def test_no_sigmoid_and_invalid_output(self):
        t=Letterbox(640,640,1,0,0)
        self.assertEqual(postprocess(prediction([([20,20,10,10],0,.1)]),t),[])
        raw=prediction([]);raw[0,40,100]=np.nan
        with self.assertRaises(ValueError):postprocess(raw,t)
        with self.assertRaises(ValueError):preprocess(np.zeros((0,10,3),np.uint8))

    def test_preview_scales_boxes_without_changing_original_results(self):
        image=np.zeros((720,1280,3),np.uint8)
        detections=[dict(class_id=0,class_name='person',confidence=.9,bbox_xyxy=[100,200,400,600])]
        preview=annotate(image,detections,20,dict(gpu_ms=18,detection_ms=30),640)
        self.assertEqual(preview.shape,(360,640,3))
        self.assertTrue(preview[100,50].any());self.assertTrue(preview[300,200].any())
        self.assertFalse(preview[200,100].any())
        self.assertEqual(detections[0]['bbox_xyxy'],[100,200,400,600])


class FreshnessTests(unittest.TestCase):
    def test_raw_and_annotated_share_sequence_without_overlay_leak(self):
        store=SnapshotStore(max_age=1);server=SnapshotServer(store,port=0)
        conn=http.client.HTTPConnection('127.0.0.1',server.server.server_address[1],timeout=2)
        result=dict(sequence=12,run_id='dual-test',width=1280,height=720,annotated_width=640,annotated_height=360)
        try:
            store.update(b'annotated-jpeg',result,time.monotonic(),raw_jpeg=b'original-jpeg')
            for path,expected in [('/raw.jpg',b'original-jpeg'),('/frame.jpg',b'annotated-jpeg')]:
                conn.request('GET',path+'?after=11&wait_ms=50');response=conn.getresponse()
                self.assertEqual(response.status,200);self.assertEqual(response.read(),expected)
                self.assertEqual(response.getheader('X-Frame-Sequence'),'12')
            store.invalidate()
            for path in ['/raw.jpg','/frame.jpg']:
                conn.request('GET',path);response=conn.getresponse();response.read();self.assertEqual(response.status,204)
        finally:conn.close();server.close()

    def test_jpeg_worker_keeps_newest_frame_and_drops_stale_input(self):
        config=read_config();store=SnapshotStore();worker=LatestJpegWorker(config,store)
        image=np.zeros((72,128,3),np.uint8)
        timing=dict(gpu_ms=18.,detection_ms=30.)
        try:
            for sequence in range(500):
                worker.submit(Frame(image,sequence,time.monotonic(),time.time_ns()),[],timing,20,'worker-test',time.perf_counter())
            deadline=time.monotonic()+2
            while time.monotonic()<deadline:
                sample=store.get()
                if sample and sample[1]['sequence']==499:break
                time.sleep(.005)
            else:self.fail('Latest JPEG was not encoded')
            self.assertEqual(sample[1]['run_id'],'worker-test')
            self.assertEqual(cv2.imdecode(np.frombuffer(sample[0],np.uint8),cv2.IMREAD_COLOR).shape,image.shape)
            self.assertGreater(worker.status()['dropped_pending_frames'],0)
            self.assertEqual(worker.status()['errors'],0)
            store.invalidate()
            worker.submit(Frame(image,500,time.monotonic()-2,time.time_ns()),[],timing,20,'worker-test',time.perf_counter())
            deadline=time.monotonic()+1
            while worker.status()['stale_frames']==0 and time.monotonic()<deadline:time.sleep(.005)
            self.assertIsNone(store.get());self.assertGreater(worker.status()['stale_frames'],0)
        finally:worker.close()
        self.assertFalse(worker.thread.is_alive())

    def test_shared_client_handles_new_model_session_with_lower_frame_sequence(self):
        store=SnapshotStore(max_age=.2);server=SnapshotServer(store,port=0)
        client=SnapshotClient(server.server.server_address[1],poll_fps=60,max_age=.2)
        jpeg=cv2.imencode('.jpg',np.zeros((36,64,3),np.uint8))[1].tobytes()
        def publish(run,sequence):
            store.update(jpeg,dict(run_id=run,sequence=sequence,width=1280,height=720,
                annotated_width=64,annotated_height=36,fps=20),time.monotonic())
        def wait_run(run):
            deadline=time.monotonic()+2
            while time.monotonic()<deadline:
                packet=client.take_latest()
                if packet and packet['run_id']==run:return packet
                time.sleep(.005)
            self.fail('No fresh packet for '+run)
        try:
            publish('old',1000);client.start();old=wait_run('old')
            self.assertEqual(old['sequence'],1000)
            publish('new',1);new=wait_run('new')
            self.assertEqual(new['sequence'],1);self.assertEqual(new['width'],64)
            self.assertEqual(new['jpeg'],jpeg)
            store.invalidate();time.sleep(.25)
            self.assertIsNone(client.take_latest())
            self.assertEqual(client.duplicates,0)
        finally:client.close();server.close()

    def test_camera_single_slot_duplicate_and_stale(self):
        camera=LatestCamera(read_config())
        image=np.zeros((10,10,3),np.uint8)
        camera.latest=Frame(image,100,time.monotonic(),time.time_ns())
        self.assertIsNotNone(camera.newer_than(99));self.assertIsNone(camera.newer_than(100))
        camera.latest=Frame(image,101,time.monotonic()-2,time.time_ns())
        self.assertIsNone(camera.newer_than(100))

    def test_http_overwrite_freshness_and_disconnect(self):
        store=SnapshotStore(max_age=.1);server=SnapshotServer(store,port=0)
        port=server.server.server_address[1]
        def get(path):
            c=http.client.HTTPConnection('127.0.0.1',port,timeout=1)
            c.request('GET',path);r=c.getresponse();data=r.read();code=r.status;c.close();return code,data
        try:
            for i in range(1000):store.update(b'jpeg',dict(sequence=i,width=1280,height=720),time.monotonic())
            self.assertEqual(get('/frame.jpg?after=998'),(200,b'jpeg'))
            self.assertEqual(get('/frame.jpg?after=999')[0],204)
            self.assertEqual(get('/frame.jpg?after=bad')[0],400)
            store.result=(b'old',dict(sequence=1000),time.monotonic()-1)
            self.assertEqual(get('/frame.jpg')[0],204)
            store.set_status(dict(state='running'))
            self.assertEqual(json.loads(get('/status')[1])['state'],'running')
            deadline=time.monotonic()+1
            while server.server.slots._value!=4 and time.monotonic()<deadline:time.sleep(.005)
            self.assertEqual(server.server.slots._value,4)
        finally:server.close()


if __name__=='__main__':unittest.main()
