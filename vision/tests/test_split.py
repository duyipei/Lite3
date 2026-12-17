"""Local loopback and in-memory data only."""
import http.client
import json
import socket
import sys
import threading
import time
import unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from camera_adapter import Frame
from detector_node import result_for
from relay import Relay
from results_feed import Feed
from stream import HEADER,HELLO,read_exact,units
from settings import read_config


class SplitTests(unittest.TestCase):
    def test_slow_branch_waits_for_keyframe_after_loss(self):
        a,b=socket.socketpair()
        with a,b:
            a.settimeout(1)
            import struct
            b.sendall(struct.pack('!QH',time.monotonic_ns(),1)+b'x')
            for n in (1,3,4):
                b.sendall(HEADER.pack(b'x'*16,n,time.monotonic_ns(),n,n!=3,1)+b'a')
            r=units(a)
            self.assertEqual([next(r)[0]['sequence'] for _ in range(2)],[1,4])

    def test_two_subscribers_share_identical_compressed_frame(self):
        cfg=read_config()
        cfg['relay_port']=0
        with Relay(cfg) as server:
            t=threading.Thread(target=server.serve_forever,daemon=True)
            t.start()
            try:
                with socket.create_connection(server.server_address,timeout=2) as a, socket.create_connection(server.server_address,timeout=2) as b:
                    out=[]
                    workers=[threading.Thread(target=lambda s:out.append(next(units(s))),args=(s,)) for s in (a,b)]
                    for w in workers:w.start()
                    for _ in range(100):
                        if len(server.clients)==2:break
                        time.sleep(.005)
                    payload=b'\x00\x00\x00\x01\x65abcd'
                    server.distribute(HEADER.pack(b'1'*16,12,time.monotonic_ns(),55,1,len(payload))+payload)
                    for w in workers:w.join(2)
                    self.assertEqual(len(out),2)
                    for m,data in out:
                        self.assertEqual(data,payload)
                        self.assertEqual(m['sequence'],12)
                        self.assertEqual(m['camera_id'],cfg['camera_id'])
            finally:
                server.distribute(None)
                server.shutdown()

    def test_metadata_without_image_output(self):
        meta=dict(stream_id='abc',camera_id='wide',source_ns=time.monotonic_ns(),source_pts_ns=321,sequence=80)
        frame=Frame(np.zeros((90,160,3),np.uint8),500,time.monotonic(),time.time_ns(),meta=meta)
        d=dict(class_id=0,class_name='person',confidence=.7,bbox_xyxy=[3,5,60,80])
        result=result_for(frame,'run',[d],dict(gpu_ms=10.),22)
        self.assertEqual(result['sequence'],80)
        feed=Feed(0)
        feed.start()
        try:
            feed.publish(result)
            c=http.client.HTTPConnection(*feed.server_address,timeout=2)
            c.request('GET','/events')
            res=c.getresponse()
            self.assertEqual(json.loads(res.readline()),result)
            res.close()
            c.close()
            c=http.client.HTTPConnection(*feed.server_address,timeout=2)
            c.request('GET','/frame.jpg')
            self.assertEqual(c.getresponse().status,404)
            c.close()
        finally:feed.close()

    def test_standalone_detector_heartbeat_without_preview(self):
        import tempfile
        from unittest.mock import patch
        import detector_node as node
        cfg=read_config()
        cfg.update(http_port=0,ros_enabled=False)
        class FakeCamera:
            def __init__(self,*args):self.seq=0
            def start(self):pass
            def close(self):pass
            def status(self):
                return dict(connected=True,camera_receive_fps=30,camera_input_fps=None,overwritten_frames=0,stale_frames=0)
            def newer_than(self,last):
                self.seq+=1
                meta=dict(stream_id='A',camera_id='fixture',source_ns=time.monotonic_ns(),
                          source_pts_ns=self.seq,sequence=self.seq)
                return Frame(np.zeros((8,16,3),np.uint8),self.seq,time.monotonic(),time.time_ns(),meta=meta)
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            with patch.object(node,'ROOT',root),patch.object(node,'read_config',return_value=cfg), \
                 patch.object(node,'LatestCamera',FakeCamera),patch.object(node,'TensorRTModel'), \
                 patch.object(node,'detect',return_value=([],dict(gpu_ms=0.))), \
                 patch.object(node.signal,'signal'),patch.object(node.subprocess,'check_output',return_value='no'), \
                 patch.object(sys,'argv',['test','--duration','.15']):
                node.main()
            d=root/'results/live'
            self.assertEqual(json.loads((d/'status.json').read_text())['state'],'stopped')
            self.assertEqual(json.loads((d/'latest_detections.json').read_text())['stream_id'],'A')
