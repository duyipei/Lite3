"""Owned isolated test jobs, with stdin lease and resource protection.

Production navigation/camera are observed only; no service restarts or cleanup
by process name. Loss of the controlling SSH stops only this run's children.
"""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time

from stress_test.core import Resources,guard_reason,stop_owned,summary,write_json,descendant
from stress_test.factory_launch import isolated_environment


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--case',required=True);parser.add_argument('--seconds',type=float,default=600)
    parser.add_argument('--cpu-duty',type=float,default=0);parser.add_argument('--cpu-workers',type=int,default=2)
    parser.add_argument('--min-available-mb',type=float,default=1024);parser.add_argument('--max-temperature',type=float,default=85)
    parser.add_argument('--bag');parser.add_argument('--factory',default='/home/ysc/lite_cog_ros2');args=parser.parse_args()
    isolated_environment()
    if not 0<=args.cpu_duty<=90 or not 0<=args.cpu_workers<=max(1,os.cpu_count() or 1):parser.error('Invalid CPU profile')
    case=Path(args.case).resolve();spec=json.loads((case/'TEST_ONLY.json').read_text())
    output=case/('run_'+str(os.getpid()));output.mkdir(exist_ok=False);os.environ['LITE3_STRESS_CASE']=str(case)
    os.environ['LITE3_STRESS_FACTORY']=args.factory;os.environ['LITE3_STRESS_REPLAY']='1' if args.bag else '0'
    if args.bag and not Path(args.bag).is_dir():raise ValueError('Replay bag does not exist on Jetson')
    sampler=Resources();initial=sampler.sample();guard=guard_reason(initial,args.min_available_mb,args.max_temperature)
    import hashlib
    factory_inputs=[Path(args.factory)/'nav/src/hdl_localization/launch/lite_localization.launch.py',
                    Path(args.factory)/'nav/src/dr_nav2/config/lite_nav2.yaml']
    before={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in factory_inputs}
    available=initial['memory_bytes']['MemAvailable']
    if guard or spec['ndt_memory_screen_bytes']+args.min_available_mb*1024**2>available:
        report=dict(type='result',status='resource_budget_rejected',guard=guard or 'conservative_NDT_memory_screen',
                    output=str(output),case=spec,resource=initial)
        write_json(output/'peer_result.json',report);print(json.dumps(report),flush=True);return 2
    # Only one test navigation stack per isolated domain, across SSH sessions.
    import fcntl
    lock=Path('/tmp/lite3_stress_domain_'+os.environ['ROS_DOMAIN_ID']+'.lock').open('a')
    fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    lease=[time.monotonic()];stopping=threading.Event()
    def control():
        for line in sys.stdin:
            try:
                value=json.loads(line)
                if value.get('op')=='heartbeat':lease[0]=time.monotonic()
                elif value.get('op')=='stop':stopping.set();return
            except ValueError:stopping.set();return
        stopping.set()
    threading.Thread(target=control,daemon=True).start()
    for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGHUP):signal.signal(sig,lambda *_:stopping.set())
    children=[];logs=[];samples=[];reason='completed';start=time.monotonic();nav=None;probe=None;observer=None;run_log_bytes=0;log_cursor=0
    cleanup_lock=threading.Lock();watch_reason=[None]
    def cleanup():
        with cleanup_lock:
            for name,process in reversed(children):stop_owned(process)
    def independent_watchdog():
        # Still runs if a slow SSH receiver blocks main-thread stdout.
        resource_reader=Resources()
        while not stopping.wait(.5):
            if time.monotonic()-lease[0]>8:watch_reason[0]='controller_lease_expired'
            else:
                guard=guard_reason(resource_reader.sample(watch=False),args.min_available_mb,args.max_temperature)
                if guard:watch_reason[0]='aborted_guard:'+guard
            if watch_reason[0]:stopping.set();break
        cleanup()
    def spawn(name,command,environment=None):
        with cleanup_lock:
            if stopping.is_set():raise RuntimeError('Controller stopped before test child startup')
            stream=(output/(name+'.log')).open('xb');logs.append(stream)
            owned=[sys.executable,'-m','stress_test.owned_exec',str(os.getpid())]+command
            process=subprocess.Popen(owned,stdout=stream,stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL,
                                     start_new_session=True,env=environment)
            children.append((name,process));return process
    try:
        observer_env=dict(os.environ,ROS_DOMAIN_ID='0',ROS_LOCALHOST_ONLY='0')
        observer=spawn('production_observer',[sys.executable,'-m','stress_test.observe_worker','--seconds',str(args.seconds+30)],observer_env)
        if args.cpu_duty:
            for i in range(args.cpu_workers):spawn('cpu_'+str(i),[sys.executable,'-m','stress_test.cpu_worker','--duty',str(args.cpu_duty)])
        nav=spawn('factory_navigation',['ros2','launch',str(Path(__file__).with_name('factory_launch.py')),'--noninteractive'])
        probe=spawn('planner_probe',[sys.executable,'-m','stress_test.nav_probe','--case',str(case),'--output',str(output),'--seconds',str(args.seconds)])
        threading.Thread(target=independent_watchdog,daemon=True).start()
        if args.bag:
            help_text=subprocess.check_output(['ros2','bag','play','--help'],text=True)
            if '--clock' not in help_text:raise RuntimeError('This rosbag2 lacks --clock; replay refused')
            topics=['/rslidar_points','/imu/data','/odom','/tf','/tf_static','/initialpose']
            command=['ros2','bag','play',args.bag,'--clock','--topics']+topics
            if '--loop' in help_text:command.insert(4,'--loop')
            spawn('scan_replay',command)
        print(json.dumps(dict(type='ready',output=str(output),ros_domain_id=int(os.environ['ROS_DOMAIN_ID']))),flush=True)
        with (output/'resources.jsonl').open('x') as stream:
            while time.monotonic()-start<args.seconds:
                if stopping.is_set():reason=watch_reason[0] or 'controller_disconnected_or_stopped';break
                if time.monotonic()-lease[0]>8:reason='controller_lease_expired';break
                sample=sampler.sample()
                for process in sample['processes']:process['scope']='isolated_navigation' if descendant(process['pid'],nav.pid) else 'production_or_other'
                samples.append(sample);stream.write(json.dumps(sample)+'\n');stream.flush()
                print(json.dumps(dict(type='sample',resource=sample,elapsed=time.monotonic()-start)),flush=True)
                guard=guard_reason(sample,args.min_available_mb,args.max_temperature)
                if guard:reason='aborted_guard:'+guard;break
                if nav.poll() is not None:reason='factory_launch_exit:'+str(nav.returncode);break
                log_path=output/'factory_navigation.log'
                if log_path.exists():
                    import re
                    with log_path.open('rb') as runtime_log:
                        runtime_log.seek(log_cursor);content=runtime_log.read(128*1024).decode(errors='replace');log_cursor=runtime_log.tell()
                    if re.search(r'process has died|Segmentation fault|std::bad_alloc|out of memory|CUDA.*(?:invalid|error)',content,re.I):
                        reason='navigation_process_failure_in_log';break
                if probe.poll() is not None and time.monotonic()-start<args.seconds-2:
                    reason='planner_probe_exit:'+str(probe.returncode);break
                stopping.wait(1)
    except Exception as error:reason=watch_reason[0] or 'setup_error:'+str(error)
    finally:
        stopping.set()
        log_path=output/'factory_navigation.log'
        if log_path.exists():run_log_bytes=log_path.stat().st_size
        cleanup()
        for stream in logs:stream.close()
    progress=output/'nav_result.json';nav_result=json.loads(progress.read_text()) if progress.exists() else None
    entries=[]
    for name,process in children:entries.append(dict(name=name,pid=process.pid,returncode=process.returncode))
    fatal=[]
    import re
    logfile=output/'factory_navigation.log'
    if logfile.exists():
        with logfile.open('rb') as stream:
            begin=max(0,run_log_bytes-1024*1024);stream.seek(begin);tail=stream.read(run_log_bytes-begin).decode(errors='replace')
        fatal=[line[-500:] for line in tail.splitlines() if re.search(r'process has died|Segmentation fault|std::bad_alloc|out of memory|CUDA.*(?:invalid|error)',line,re.I)][:20]
    if fatal and reason=='completed':reason='navigation_process_failure_in_log'
    observations=[];observer_log=output/'production_observer.log'
    if observer_log.exists():
        for line in observer_log.read_text(errors='replace').splitlines():
            try:
                value=json.loads(line)
                if value.get('production_observer'):observations.append(value)
            except ValueError:pass
    observed={}
    if observations:
        first,last=observations[0],observations[-1]
        observed=dict(samples=len(observations),
            production_goal_aborts_delta=max(0,last['navigation_goals']['aborted']-first['navigation_goals']['aborted']),
            goals_at_start=first['navigation_goals'],goals_at_end=last['navigation_goals'],
            camera_disconnected_samples=sum((v.get('vision') or {}).get('state')=='camera_disconnected' for v in observations),
            ndt_samples_delta=last['ndt']['samples']-first['ndt']['samples'])
    result=dict(type='result',status=reason,output=str(output),resources=summary(samples),nav=nav_result,fatal_log_lines=fatal,production_observation=observed,
                processes=entries,physical_motion_commands_sent=False,production_services_modified=False,
                factory_inputs_sha256_before=before,factory_inputs_unchanged=all(hashlib.sha256(Path(p).read_bytes()).hexdigest()==digest for p,digest in before.items()),
                ndt_matching_scope='scan replay' if args.bag else 'map loading only; full registration indexing/matching requires replay',
                duration_seconds=time.monotonic()-start)
    write_json(output/'peer_result.json',result);print(json.dumps(result,allow_nan=False),flush=True)
    return 0 if reason=='completed' else 2


if __name__=='__main__':raise SystemExit(main())
