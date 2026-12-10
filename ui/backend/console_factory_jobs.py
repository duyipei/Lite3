"""Explicit map preparation using only installed factory sensors and navigation."""
from pathlib import Path
import tempfile
import factory_named_maps as named


def ensure_lidar(factory, project, jobs, programs):
    sources=[a for a in programs if a and Path(a[0]).name=='livox_ros_driver2_node']
    if len(sources)>1:raise ValueError('存在多个雷达驱动，拒绝重复启动')
    if sources:
        if not sources[0][0].startswith(str(Path(factory)/'driver/')):raise ValueError('雷达来源不是已审查的原厂路径')
        return {'reused':True}
    if jobs.active('lidar'):return jobs.records['lidar']
    job=Path(tempfile.mkdtemp(prefix='factory_console_lidar_',dir=str(Path(project)/'results')))
    command='source /opt/ros/foxy/setup.bash && source %s/driver/mid360_ws/install/setup.bash && exec ros2 launch --noninteractive livox_ros_driver2 msg_MID360_launch.py' % factory
    return jobs.spawn('lidar',['bash','--noprofile','--norc','-c',command],job,'msg_MID360_launch.py')


def prepare_navigation(factory, project, jobs, name):
    named.validate_named_files(factory,name)
    named.require_idle()
    if jobs.active('mapping'):raise ValueError('请先结束建图并保存地图')
    job=Path(tempfile.mkdtemp(prefix='factory_console_navigation_',dir=str(Path(project)/'results')))
    source=getattr(named,'__source__',None) or Path(named.__file__).read_text()
    (job/'factory_named_maps.py').write_text(source)
    runner=job/'run_navigation.py'
    runner.write_text('import sys\nfrom pathlib import Path\nimport factory_named_maps as named\n'
        +'named.PROJECT_ROOT=Path(%r)\nnamed.FACTORY_ROOT=Path(%r)\n' % (str(project),str(factory))
        +'sys.argv=[sys.argv[0],"navigation",%r,"--rviz","local"]\nnamed.main()\n' % name)
    entry=jobs.spawn('navigation',['/usr/bin/python3','-u',str(runner)],job,str(runner))
    entry['name']=name;named.write_record(jobs.file,jobs.records)
    return entry
