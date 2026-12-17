#!/usr/bin/env python3
"""Local x86_64 RViz with native ROS messages carried over authenticated SSH."""
from pathlib import Path
import argparse,fcntl,json,os,signal,subprocess,sys,time,yaml
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'ui/backend'))
from factory_rviz_state import companion, load_local_map


def main():
    parser=argparse.ArgumentParser();parser.add_argument('map_yaml',type=Path);parser.add_argument('--mapping',action='store_true');args=parser.parse_args()
    local=load_local_map(args.map_yaml)
    pcd=companion(local['yaml'])
    if pcd is None:
        raise SystemExit('缺少本地 PCD')
    remote_map=Path('/home/ysc/lite_cog_ros2/system/map')
    if pcd.parent!=Path(local['yaml']).parent:
        remote_map/=pcd.stem
    lock=(ROOT/'results/local_rviz.lock').open('a')
    try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    except BlockingIOError:raise SystemExit('本机 RViz 会话已运行。切换地图前请先关闭原 RViz 窗口。')
    deployment=json.loads((ROOT/'results/console_release.json').read_text())
    out=ROOT/'results'/('local_rviz_'+time.strftime('%Y%m%d_%H%M%S'));out.mkdir()
    import hashlib
    descriptor=dict(local['descriptor'],pcd_path=str(remote_map/pcd.name),
                    pcd_sha256=hashlib.sha256(pcd.read_bytes()).hexdigest())
    (out/'expected_map.json').write_text(json.dumps(descriptor))
    config_source=ROOT/('restored/factory/slam/src/faster_lio/config/c16.rviz' if args.mapping else 'restored/factory/nav/src/dr_nav2/rviz/dr_nav2.rviz')
    config=yaml.safe_load(config_source.read_text())
    config.setdefault('Visualization Manager',{}).setdefault('Global Options',{})['Frame Rate']=20
    geometry=config.setdefault('Window Geometry',{});geometry['Hide Left Dock']=False;geometry['Hide Right Dock']=False
    (out/'local.rviz').write_text(yaml.safe_dump(config,sort_keys=False))
    os.environ['ROS_LOG_DIR']=str(out/'ros_logs')
    processes=[];logs=[];stopped=False
    def spawn(command,filename):
        stream=(out/filename).open('ab',buffering=0);logs.append(stream)
        p=subprocess.Popen(command,stdout=stream,stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL,start_new_session=True);processes.append(p);return p
    def stop(*unused):
        nonlocal stopped
        stopped=True
    signal.signal(signal.SIGINT,stop);signal.signal(signal.SIGTERM,stop)
    try:
        map_process=spawn(['/opt/ros/galactic/lib/nav2_map_server/map_server','--ros-args','-r','__node:=lite3_local_map_server','-p','yaml_filename:='+str(args.map_yaml.resolve())],'map_server.log')
        import rclpy
        from lifecycle_msgs.srv import ChangeState
        rclpy.init();node=rclpy.create_node('lite3_local_map_activation');client=node.create_client(ChangeState,'/lite3_local_map_server/change_state')
        if not client.wait_for_service(timeout_sec=10):raise RuntimeError('本地 map_server 未就绪')
        for value in (1,3):
            req=ChangeState.Request();req.transition.id=value;f=client.call_async(req);rclpy.spin_until_future_complete(node,f,timeout_sec=10)
            if not f.done() or not f.result().success:raise RuntimeError('本地地图激活失败')
        node.destroy_node();rclpy.shutdown()
        bridge=spawn(['/usr/bin/python3',str(ROOT/'rviz/factory_rviz_transport.py'),'--side','local','--expected-map-file',str(out/'expected_map.json'),'--state-file',str(out/'link.json'),'--delivery-file',str(out/'delivery.json'),'--remote-script',deployment['release']+'/factory_rviz_transport.py'],'bridge.log')
        rviz=spawn(['/opt/ros/galactic/lib/rviz2/rviz2','-d',str(out/'local.rviz'),'--ros-args','-p','use_sim_time:=true'],'rviz.log')
        record={'launcher_pid':os.getpid(),'rviz_pid':rviz.pid,'bridge_pid':bridge.pid,'map_server_pid':map_process.pid,'map_yaml':str(args.map_yaml.resolve()),'domain':93,'rendering':'VM x86_64','job':str(out),'mapping':args.mapping}
        (out/'session.json').write_text(json.dumps(record,indent=2));(ROOT/'results/local_rviz_current.json').write_text(json.dumps(record,indent=2))
        print(json.dumps(record),flush=True)
        while not stopped and rviz.poll() is None:
            if bridge.poll() is not None:raise RuntimeError('SSH 数据桥已退出，请查看 '+str(out/'bridge.log'))
            time.sleep(.2)
    finally:
        for p in reversed(processes):
            if p.poll() is None:p.send_signal(signal.SIGINT)
        for p in reversed(processes):
            try:p.wait(timeout=4)
            except subprocess.TimeoutExpired:p.terminate()
        for stream in logs:stream.close()
    return 0

if __name__=='__main__':raise SystemExit(main())
