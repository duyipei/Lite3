#!/usr/bin/env python3
"""仅本地转换使用：记录原厂 projected_map 元数据和三值统计。"""
import collections
import json
import sys
import time
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile, DurabilityPolicy

rclpy.init()
n=rclpy.create_node('lite3_local_grid_validation')
done=[]
def received(m):
    p=m.info.origin.position;q=m.info.origin.orientation
    doc={'width':m.info.width,'height':m.info.height,'resolution':m.info.resolution,
         'origin_position':[p.x,p.y,p.z],'origin_orientation':[q.x,q.y,q.z,q.w],
         'counts':dict(collections.Counter(m.data))}
    with open(sys.argv[1],'x') as f:json.dump(doc,f,indent=2)
    done.append(True)
n.create_subscription(OccupancyGrid,sys.argv[2] if len(sys.argv)>2 else '/projected_map',received,
                      QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
end=time.monotonic()+125
while not done and time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.2)
n.destroy_node();rclpy.shutdown()
raise SystemExit(0 if done else 1)
