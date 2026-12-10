#!/usr/bin/env python3
"""在隔离的本地 ROS 域中，用 Galactic map_server 回读转换输出。"""
import collections
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import rclpy
from lifecycle_msgs.srv import ChangeState
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile, DurabilityPolicy

directory=Path(sys.argv[1]).resolve()
maps=list(directory.glob('*.yaml'))
if len(maps)!=1:raise SystemExit('目录中需要唯一 YAML')
os.environ.update(ROS_LOCALHOST_ONLY='1',ROS_DOMAIN_ID='83',ROS_LOG_DIR=str(directory/'readback_ros_logs'))
with (directory/'readback.log').open('w') as log:
    process=subprocess.Popen(['/opt/ros/galactic/lib/nav2_map_server/map_server','--ros-args',
        '-r','__node:=lite3_local_readback','-p','yaml_filename:='+str(maps[0])],stdout=log,stderr=subprocess.STDOUT)
    try:
        rclpy.init();node=rclpy.create_node('lite3_local_readback_client')
        client=node.create_client(ChangeState,'/lite3_local_readback/change_state')
        if not client.wait_for_service(timeout_sec=10):raise RuntimeError('本地 map_server 未就绪')
        for transition in [1,3]:
            req=ChangeState.Request();req.transition.id=transition
            f=client.call_async(req);rclpy.spin_until_future_complete(node,f,timeout_sec=10)
            if not f.done() or not f.result().success:raise RuntimeError('本地 lifecycle 失败')
        result=[]
        def received(m):
            result.append({'width':m.info.width,'height':m.info.height,'resolution':m.info.resolution,
                           'counts':{str(k):v for k,v in collections.Counter(m.data).items()}})
        node.create_subscription(OccupancyGrid,'/map',received,
                                 QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        deadline=time.monotonic()+10
        while not result and time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.2)
        if not result:raise RuntimeError('本地地图未发布')
        raw=json.loads((directory/'projected_grid.json').read_text())
        same=all(result[0][k]==raw[k] for k in ['width','height','resolution','counts'])
        (directory/'readback_validation.json').write_text(json.dumps({'matches_projected_map':same,**result[0]},indent=2))
        print('Galactic map_server readback matches original projected map:',same)
        if not same:raise RuntimeError('地图分类或几何改变')
    finally:
        if rclpy.ok():rclpy.shutdown()
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:process.wait(timeout=5)
            except subprocess.TimeoutExpired:process.terminate();process.wait(timeout=5)
