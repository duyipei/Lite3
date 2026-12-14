"""New isolated launch; factory source/config are read-only, no motion bridge."""
import ast
import hashlib
import json
import os
from pathlib import Path


def isolated_environment():
    domain=int(os.environ.get('ROS_DOMAIN_ID','0'))
    if not 90<=domain<=99 or os.environ.get('ROS_LOCALHOST_ONLY')!='1':
        raise RuntimeError('Stress navigation requires local-only ROS_DOMAIN_ID 90..99')


def factory_ndt_parameters(factory,map_pcd):
    source=Path(factory)/'nav/src/hdl_localization/launch/lite_localization.launch.py'
    tree=ast.parse(source.read_text());functions=[f for f in tree.body if isinstance(f,ast.FunctionDef) and f.name=='launch_hdl_localization_composition']
    if len(functions)!=1:raise ValueError('Factory NDT launch function not recognized')
    calls=[n for n in ast.walk(functions[0]) if isinstance(n,ast.Call) and isinstance(n.func,ast.Name) and n.func.id=='Node']
    if len(calls)!=1:raise ValueError('Factory NDT launch structure not recognized')
    allowed={'package','executable','parameters','remappings','name','output'}
    if any(k.arg not in allowed for k in calls[0].keywords):raise ValueError('Unrecognized extra factory Node launch options')
    keywords={k.arg:ast.literal_eval(k.value) for k in calls[0].keywords}
    if keywords.get('package')!='hdl_localization' or keywords.get('executable')!='hdl_localization_composition':
        raise ValueError('Refusing unexpected executable')
    changed=0
    for params in keywords['parameters']:
        if 'globalmap_pcd' in params:params['globalmap_pcd']=str(map_pcd);changed+=1
    if changed!=1:raise ValueError('Expected one factory PCD path')
    return keywords,hashlib.sha256(source.read_bytes()).hexdigest()


def generate_launch_description():
    isolated_environment()
    from launch import LaunchDescription
    from launch.actions import GroupAction,IncludeLaunchDescription
    from launch.launch_description_sources import PythonLaunchDescriptionSource
    from launch_ros.actions import Node,SetRemap
    from ament_index_python.packages import get_package_share_directory
    case=Path(os.environ['LITE3_STRESS_CASE']).resolve()
    if not (case/'TEST_ONLY.json').is_file():raise ValueError('Only TEST_ONLY datasets are accepted')
    factory=Path(os.environ.get('LITE3_STRESS_FACTORY','/home/ysc/lite_cog_ros2')).resolve()
    kwargs,digest=factory_ndt_parameters(factory,case/'map.pcd')
    replay=os.environ.get('LITE3_STRESS_REPLAY')=='1'
    if replay:kwargs['parameters'].append({'use_sim_time':True})
    config=factory/'nav/src/dr_nav2/config/lite_nav2.yaml'
    if not config.is_file():raise ValueError('Factory Nav2 config missing')
    # Keep the exact audited parameters; change only the map source and output
    # isolation. No factory launch, TF implementation or model is overwritten.
    launch=Path(get_package_share_directory('nav2_bringup'))/'launch/bringup_launch.py'
    nav=IncludeLaunchDescription(PythonLaunchDescriptionSource(str(launch)),launch_arguments={
        'map':str(case/'map.yaml'),'params_file':str(config),'autostart':'True','use_sim_time':'True' if replay else 'False'}.items())
    return LaunchDescription([GroupAction([
        SetRemap(src='/cmd_vel',dst='/lite3_stress/cmd_vel'),
        SetRemap(src='/cmd_vel_corrected',dst='/lite3_stress/cmd_vel_corrected'),
        Node(**kwargs),nav])])
