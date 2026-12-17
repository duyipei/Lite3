"""Jetson batch helpers. Pins come from the live installation (2026-12-15)."""
import hashlib
import json
import os
from pathlib import Path
import re
import runpy
import time

PINS = {
    '/home/ysc/lite_cog_ros2/system/scripts/lidar/start_livox.sh': '48ed1aef79b29895c2cf16dfaa254f360114443b2659ef2e6279a2982242ef48',
    '/home/ysc/lite_cog_ros2/system/scripts/transfer/start_transfer.sh': 'dc8904fd5a86bc62bcbf336147245623f12c2fdead5235b1c6db71d42d843f85',
    '/home/ysc/lite_cog_ros2/slam/install/faster_lio/lib/faster_lio/run_mapping_online': '5a1324bfe3ddcd9bed94ab0e150af44b05990afa539ce41e73ccd9dd5038fe25',
    '/home/ysc/lite_cog_ros2/slam/install/faster_lio/share/faster_lio/launch/mapping_c16.launch.py': '31fa711b1562988820d3d93b9ae03a1db20eed2fc8f8dfd215749f9fe4f8fc6d',
    '/home/ysc/lite_cog_ros2/slam/install/faster_lio/share/faster_lio/config/c16.yaml': '3cbfd88139dd37dd30337ab8de7b147bd3917adb4258a7f2cddfc9181971a1fa',
    '/home/ysc/lite_cog_ros2/driver/mid360_ws/install/livox_ros_driver2/share/livox_ros_driver2/config/MID360_config.json': 'd600f2d3b45fdf89de61ef0343fb7c138259b6c107d1542b8229b86c69cb907a',
    '/home/ysc/lite_cog_ros2/driver/mid360_ws/install/livox_ros_driver2/share/livox_ros_driver2/launch_ROS2/msg_MID360_launch.py': '0b37516dadac8c5a65a6d62553f1b963748d421b839696c99fa64ced76007dd5',
    '/home/ysc/lite_cog_ros2/driver/mid360_ws/install/livox_ros_driver2/lib/livox_ros_driver2/livox_ros_driver2_node': 'e32eae59d85dfbc1ac1a3f655342522e44bc50052c265876ab3e1e93f69a18c3',
}
ROOT = Path('/home/ysc/lite_cog_ros2')
ACTIONS = {
    'mapping': ['DeclareLaunchArgument', 'faster_lio/run_mapping_online', 'rviz2/rviz2'],
}


def select(actions, stage, node, declaration):
    original, kept = [], []
    for action in actions:
        if type(action) is declaration:
            key = 'DeclareLaunchArgument'
        elif type(action) is node:
            key = action._Node__package + '/' + action._Node__node_executable
        else:
            raise ValueError('未审查的嵌套或动态 Launch 动作')
        original.append(key)
        if key != 'rviz2/rviz2':
            kept.append(action)
    if original != ACTIONS[stage]:
        raise ValueError('原厂 Launch 动作与实机审计不一致')
    return kept


def describe(action):
    def value(v):
        if isinstance(v,dict):
            return {str(value(k)):value(x) for k,x in v.items()}
        if isinstance(v,(list,tuple)):
            return [value(x) for x in v]
        if isinstance(v,(str,int,float,bool,type(None))):
            return v
        try:
            return v.describe()
        except Exception:
            return 'unavailable'
    if not hasattr(action,'_Node__package'):
        return dict(type=type(action).__name__,name=value(getattr(action,'name',None)),
                    default=value(getattr(action,'default_value',None)))
    fields = ('package','node_executable','node_name','node_namespace','parameters','remappings')
    return dict(type=type(action).__name__,
                **{k:value(getattr(action,'_Node__'+k,None)) for k in fields})


def adapt(stage, directory):
    from launch import LaunchDescription
    from launch.actions import DeclareLaunchArgument
    from launch_ros.actions import Node
    from ament_index_python.packages import get_package_prefix
    if stage != 'mapping' or not Path(get_package_prefix('faster_lio')).samefile(ROOT/'slam/install/faster_lio'):
        raise RuntimeError('Faster-LIO 安装路径与审计不符')
    filename = 'mapping_c16.launch.py'
    path = next(p for p in PINS if p.endswith('/'+filename))
    if hashlib.sha256(Path(path).read_bytes()).hexdigest() != PINS[path]:
        raise ValueError('Launch 已变化')
    original = runpy.run_path(path)['generate_launch_description']().entities
    kept = select(original, stage, Node, DeclareLaunchArgument)
    result = LaunchDescription(kept)
    if len(result.entities)!=len(original)-1 or any(a is not b for a,b in zip(result.entities,original)):
        raise ValueError('Launch 动作校验失败')
    (directory/(stage+'.actions.json')).write_text(json.dumps(dict(
        source=path, sha256=PINS[path], before=ACTIONS[stage], after=ACTIONS[stage][:-1])))
    before = [describe(a) for a in original]
    (directory/'mapping/launch_actions.json').write_text(json.dumps(dict(
        source=path,sha256=PINS[path],before=before,after=[describe(a) for a in result.entities],
        removed=before[-1],identity_verified=True),default=str))
    return result


def adapter(job, stage):
    script = job/(stage+'.launch.py')
    script.write_text("from pathlib import Path\nimport runpy\nadapt = runpy.run_path(str(Path(__file__).with_name('factory_mapping_orchestrator.py')))['adapt']\n"
                      "def generate_launch_description():\n    return adapt(%r, Path(__file__).parent)\n" % stage)
    return hashlib.sha256(script.read_bytes()).hexdigest()
