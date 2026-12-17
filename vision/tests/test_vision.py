"""Meaningful math, freshness and transport tests; no CUDA/ROS required."""
import json
from pathlib import Path
import sys
import threading
import time
import unittest

import cv2
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from camera_adapter import LatestCamera, Frame
from settings import read_config
from yolo_processing import COCO_NAMES, Letterbox, postprocess, preprocess
from test_image import annotate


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
    def test_camera_single_slot_duplicate_and_stale(self):
        camera=LatestCamera(read_config())
        image=np.zeros((10,10,3),np.uint8)
        camera.latest=Frame(image,100,time.monotonic(),time.time_ns())
        self.assertIsNotNone(camera.newer_than(99));self.assertIsNone(camera.newer_than(100))
        camera.latest=Frame(image,101,time.monotonic()-2,time.time_ns())
        self.assertIsNone(camera.newer_than(100))
