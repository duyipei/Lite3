"""识别原厂 ROS launch 的导航进程；仅在显式结束操作时发正常 SIGINT。"""
from pathlib import Path
import os
import signal
import json

FACTORY='/home/ysc/lite_cog_ros2/'
PROJECT='/home/ysc/lite3_patrol_project/'
NAVIGATION_NODES={'hdl_localization_composition','controller_server','planner_server',
                  'bt_navigator','map_server','lifecycle_manager','recoveries_server','waypoint_follower'}


def factory_child_environment(**overrides):
    """UI BLAS limits must never change factory OpenMP/BLAS settings."""
    env=dict(os.environ)
    original=json.loads(env.pop('_LITE3_FACTORY_THREAD_ENV','{}'))
    for key in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS','NUMEXPR_NUM_THREADS'):
        if key in original:
            if original[key] is None:env.pop(key,None)
            else:env[key]=original[key]
    env.update(overrides);return env


def navigation_observation(owned=False):
    """Process evidence remains valid when DDS retains a dead server's last state."""
    components=[];launches=[]
    for directory in Path('/proc').iterdir():
        if not directory.name.isdigit():continue
        try:
            args=[s.decode() for s in (directory/'cmdline').read_bytes().split(b'\0') if s]
            if not args:continue
            if Path(args[0]).name in NAVIGATION_NODES:
                components.append({'pid':int(directory.name),'name':Path(args[0]).name})
            elif any(Path(a).name=='Task.py' for a in args):
                components.append({'pid':int(directory.name),'name':'Task.py'})
            if launch_matches(args):launches.append(int(directory.name))
        except (OSError,UnicodeError):pass
    return {'idle':not components and not launches and not owned,'components':components,
            'launches':launches,'owned':bool(owned)}

def launch_matches(args):
    # ros2 可能是 python3 的脚本参数，也可能是可执行入口。
    if 'launch' not in args:return False
    i=args.index('launch')
    if not any(a.endswith('/ros2') and '/opt/ros/foxy/' in a for a in args[:i]):return False
    tail=[a for a in args[i+1:] if a!='--noninteractive']
    if tail[:2]==['hdl_localization','lite_localization.launch.py']:return True
    return bool(tail and tail[0].startswith((PROJECT+'results/',PROJECT+'console_v2/results/')) and tail[0].endswith('/native_named.launch.py'))

def launch_candidates():
    result=[]
    for directory in Path('/proc').iterdir():
        if not directory.name.isdigit():continue
        try:
            args=[s.decode() for s in (directory/'cmdline').read_bytes().split(b'\0') if s]
            stat=(directory/'stat').read_text();start=stat[stat.rfind(')')+2:].split()[19]
            if launch_matches(args):result.append((int(directory.name),start,args))
        except (OSError,UnicodeError):pass
    return result

def request_navigation_stop():
    candidates=launch_candidates()
    if len(candidates)!=1:raise ValueError('无法确认唯一原厂导航 launch；请在其原始终端正常退出')
    pid,start,args=candidates[0]
    # 发送前再次核对进程身份，禁止 pkill 和遍历杀子进程。
    current=launch_candidates()
    if (pid,start,args) not in current:raise ValueError('导航进程身份已变化，请重新核验')
    if '--noninteractive' in args:
        # Foxy forwards this signal to its children. Sending them another SIGINT
        # interrupts their cleanup and can leave result futures unanswered.
        os.kill(pid,signal.SIGINT)
        return pid
    # 原始终端的 interactive launch 未必转发仅发给父 PID 的 SIGINT。
    # 先拍下该 launch 的子树，只处理原厂路径内已知导航节点，禁止整个进程组信号。
    records={}
    for directory in Path('/proc').iterdir():
        if not directory.name.isdigit():continue
        try:
            raw=(directory/'stat').read_text();fields=raw[raw.rfind(')')+2:].split()
            argv=[x.decode() for x in (directory/'cmdline').read_bytes().split(b'\0') if x]
            records[int(directory.name)]=(int(fields[1]),fields[19],argv)
        except (OSError,UnicodeError):pass
    descendants={pid}
    for _ in range(10):
        before=len(descendants)
        descendants.update(child for child,(parent,_,__) in records.items() if parent in descendants)
        if len(descendants)==before:break
    allowed={'hdl_localization_composition','controller_server','planner_server','bt_navigator',
             'map_server','lifecycle_manager','recoveries_server','static_transform_publisher','rviz2'}
    children=[]
    for child in descendants-{pid}:
        _,started,argv=records[child]
        if argv and Path(argv[0]).name in allowed and argv[0].startswith((FACTORY,'/opt/ros/foxy/')):
            children.append((child,started,argv))
    os.kill(pid,signal.SIGINT)
    for child,started,argv in children:
        try:
            raw=Path('/proc',str(child),'stat').read_text()
            now=raw[raw.rfind(')')+2:].split()[19]
            cmd=[x.decode() for x in Path('/proc',str(child),'cmdline').read_bytes().split(b'\0') if x]
            if now==started and cmd==argv:os.kill(child,signal.SIGINT)
        except (ProcessLookupError,FileNotFoundError):pass
    return pid
