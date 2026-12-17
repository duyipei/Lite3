"""Plan, run UI/isolated Jetson loads, or passively observe production Nav2."""
import argparse
import csv
import hashlib
import io
import json
import os
from pathlib import Path
import queue
import re
import shlex
import signal
import subprocess
import sys
import tarfile
import threading
import time
import uuid

from stress_test.core import ROOT,Resources,guard_reason,make_plan,generate_case,summary,stop_owned,write_json


def levels(text):
    result=[]
    for part in text.split(','):
        if '-' in part:
            start,end=map(int,part.split('-'))
            if start>end:raise argparse.ArgumentTypeError('Invalid reversed level range')
            result.extend(range(start,end+1))
        else:result.append(int(part))
    if not result or len(set(result))!=len(result) or any(not 1<=n<=10 for n in result):raise argparse.ArgumentTypeError('levels must be unique within 1..10')
    return result


def duties(text):
    result=[float(x) for x in text.split(',')]
    if not result or any(not 0<=n<=90 for n in result):raise argparse.ArgumentTypeError('CPU duty must be 0..90')
    return result


def sha256(path):
    h=hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda:stream.read(4*1024*1024),b''):h.update(block)
    return h.hexdigest()


class Remote:
    def __init__(self,args,run_id):
        from scripts.remote_access import connection
        if not re.fullmatch(r'[a-zA-Z0-9_.-]+@[a-zA-Z0-9_.-]+',args.robot):raise ValueError('Invalid robot address')
        self.ssh,self.env=connection();self.robot=args.robot;self.args=args
        self.ssh+=['-o','ServerAliveInterval=3','-o','ServerAliveCountMax=2']
        self.root='/home/'+args.robot.split('@')[0]+'/lite3_patrol_project/stress_tests/'+run_id
        self.sessions=[]

    def check(self):
        result=subprocess.run(self.ssh+[self.robot,'test -f /opt/ros/foxy/setup.bash && test -d /home/ysc/lite_cog_ros2/nav/install'],env=self.env,
                              start_new_session=True,capture_output=True,text=True,timeout=15)
        if result.returncode:raise RuntimeError(result.stderr.strip()[-500:] or 'Foxy/factory workspace not available')
        buf=io.BytesIO()
        with tarfile.open(fileobj=buf,mode='w:gz') as archive:
            for file in (ROOT/'stress_test').glob('*.py'):archive.add(file,arcname='stress_test/'+file.name)
        command='umask 077; mkdir -p '+shlex.quote(self.root+'/code')+'; tar -xzf - -C '+shlex.quote(self.root+'/code')
        result=subprocess.run(self.ssh+[self.robot,command],input=buf.getvalue(),env=self.env,start_new_session=True,capture_output=True,timeout=30)
        if result.returncode:raise RuntimeError('Independent stress-code deployment failed')

    def upload_case(self,path):
        relative='datasets/'+path.name;remote=self.root+'/'+relative
        result=subprocess.run(self.ssh+[self.robot,'mkdir -p '+shlex.quote(remote)],env=self.env,start_new_session=True,capture_output=True,timeout=15)
        result.check_returncode()
        result=subprocess.run(['rsync','-a','--ignore-existing','-e',shlex.join(self.ssh),str(path)+'/',self.robot+':'+remote+'/'],
                              env=self.env,start_new_session=True,capture_output=True,timeout=1800)
        if result.returncode:raise RuntimeError('Dataset transfer failed; no files deleted')
        return remote

    def start(self,module,arguments,domain):
        setup=('set -e; source /opt/ros/foxy/setup.bash >/dev/null; '
               'source /home/ysc/lite_cog_ros2/navigation2-foxy/install/setup.bash >/dev/null; '
               'source /home/ysc/lite_cog_ros2/nav/install/setup.bash >/dev/null; cd '+shlex.quote(self.root+'/code')+'; ')
        environment=['env','ROS_DOMAIN_ID='+str(domain),'ROS_LOCALHOST_ONLY='+('0' if domain==0 else '1'),
                     'RMW_IMPLEMENTATION=rmw_cyclonedds_cpp','PYTHONDONTWRITEBYTECODE=1','PYTHONUNBUFFERED=1',
                     'python3','-u','-m',module]+list(map(str,arguments))
        shell=setup+'exec '+shlex.join(environment)
        process=subprocess.Popen(self.ssh+[self.robot,'bash --noprofile --norc -c '+shlex.quote(shell)],env=self.env,
            stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE,start_new_session=True,text=True,bufsize=1)
        messages=queue.Queue(maxsize=512);errors=[]
        def reader():
            for line in process.stdout:
                try:value=json.loads(line)
                except ValueError:continue
                try:messages.put_nowait(value)
                except queue.Full:
                    # Keep terminal results; discard one old progress sample.
                    try:messages.get_nowait()
                    except queue.Empty:pass
                    messages.put_nowait(value)
        def stderr():
            for line in process.stderr:
                errors.append(line[-1000:])
                if len(errors)>10:errors.pop(0)
        def heartbeat():
            while process.poll() is None:
                try:process.stdin.write('{"op":"heartbeat"}\n');process.stdin.flush()
                except (OSError,ValueError):break
                time.sleep(1)
        functions=(reader,stderr,heartbeat) if module.endswith('jetson_peer') else (reader,stderr)
        for fn in functions:threading.Thread(target=fn,daemon=True).start()
        session=dict(process=process,messages=messages,errors=errors);self.sessions.append(session);return session

    def admit_case(self,case):
        script="import json;from pathlib import Path;m={s.split(':')[0]:int(s.split()[1])*1024 for s in Path('/proc/meminfo').read_text().splitlines() if s.startswith('MemAvailable:')};print(json.dumps(m))"
        result=subprocess.run(self.ssh+[self.robot,'python3 -c '+shlex.quote(script)],env=self.env,
                              start_new_session=True,capture_output=True,text=True,timeout=15)
        result.check_returncode();available=json.loads(result.stdout)['MemAvailable']
        required=case['ndt_memory_screen_bytes']+self.args.min_available_mb*1024**2
        return available>=required,dict(available_bytes=available,screen_bytes=required,scope='conservative preflight estimate; not a measured NDT capacity')

    def stop(self,session):
        process=session['process']
        if process.poll() is None:
            try:process.stdin.write('{"op":"stop"}\n');process.stdin.flush();process.stdin.close()
            except (OSError,ValueError):pass
            try:process.wait(timeout=20)
            except subprocess.TimeoutExpired:stop_owned(process,grace=3)

    def close(self):
        for session in self.sessions:self.stop(session)


def run_stage(args,case,duty,path,video_port=None,remote=None,remote_case=None):
    path.mkdir(parents=True,exist_ok=False);write_json(path/'case.json',case)
    processes=[];streams=[];samples=[];events=[];peer=None;remote_result=None;reason=None
    result=dict(case=case['label'],factor=case['factor'],indoor_reference=case['reference'],cpu_duty_per_worker=duty,
                vm_cpu_workers=args.cpu_workers,jetson_cpu_workers=args.jetson_cpu_workers,
                workload=args.workload,target=args.target,synthetic_map=True,physical_motion_commands_sent=False)
    sampler=Resources();previous_ids={};start=time.monotonic();ui=None
    def spawn(name,command):
        stream=(path/(name+'.log')).open('xb');streams.append(stream)
        environment=os.environ.copy()
        if args.offscreen:environment['QT_QPA_PLATFORM']='offscreen'
        owned=[sys.executable,'-m','stress_test.owned_exec',str(os.getpid())]+command
        process=subprocess.Popen(owned,cwd=str(ROOT),env=environment,stdin=subprocess.DEVNULL,
                                 stdout=stream,stderr=subprocess.STDOUT,start_new_session=True)
        processes.append(process);return process
    try:
        if remote and remote_case:
            command=['--case',remote_case,'--seconds',args.seconds,'--cpu-duty',duty,'--cpu-workers',args.jetson_cpu_workers,
                '--min-available-mb',args.min_available_mb,'--max-temperature',args.max_temperature]
            if args.bag:command+=['--bag',args.bag]
            peer=remote.start('stress_test.jetson_peer',command,args.ros_domain)
        if args.target in ('ui','both'):
            if duty:
                for i in range(args.cpu_workers):spawn('cpu_'+str(i),[sys.executable,'-m','stress_test.cpu_worker','--duty',str(duty)])
            command=[sys.executable,'-m','stress_test.ui_worker','--case',str(path/'case.json'),'--output',str(path/'ui'),
                     '--seconds',str(args.seconds),'--workload',args.workload]
            if video_port:command+=['--video-port',str(video_port)]
            ui=spawn('ui',command)
        while time.monotonic()-start<args.seconds+120:
            sample=sampler.sample();samples.append(sample)
            with (path/'vm_resources.jsonl').open('a') as stream:stream.write(json.dumps(sample)+'\n')
            current={p['identity']:p for p in sample['processes']}
            for identity,process in previous_ids.items():
                if identity not in current:events.append(dict(event='observed_process_disappeared',process=process,elapsed=time.monotonic()-start))
            previous_ids=current
            guard=guard_reason(sample,args.min_available_mb,args.max_temperature)
            if guard:reason='aborted_guard:'+guard;break
            if peer:
                while True:
                    try:message=peer['messages'].get_nowait()
                    except queue.Empty:break
                    with (path/'jetson_stream.jsonl').open('a') as stream:stream.write(json.dumps(message)+'\n')
                    if message.get('type')=='result':remote_result=message
                if peer['process'].poll() is not None and remote_result is None:
                    # Reader may finish one scheduling tick after SSH exits.
                    time.sleep(.1)
                    while not peer['messages'].empty():
                        value=peer['messages'].get_nowait()
                        if value.get('type')=='result':remote_result=value
                    if remote_result is None:reason='jetson_connection_or_worker_exit';break
                if remote_result and remote_result.get('status')!='completed':reason='jetson:'+remote_result.get('status','error');break
            ui_done=ui is None or ui.poll() is not None
            if any(p is not ui and p.poll() is not None for p in processes):reason='load_worker_exit';break
            peer_done=peer is None or remote_result is not None
            if ui_done and peer_done:reason='completed';break
            heartbeat=path/'ui/heartbeat.json'
            if ui and ui.poll() is None and heartbeat.exists() and time.time()-heartbeat.stat().st_mtime>10:
                reason='ui_unresponsive_10s';break
            time.sleep(1)
        if reason is None:reason='stage_timeout'
    except (OSError,subprocess.SubprocessError,ValueError) as error:reason='setup_error:'+str(error)
    finally:
        for process in reversed(processes):stop_owned(process)
        if peer:remote.stop(peer)
        for stream in streams:stream.close()
    ui_result=path/'ui/result.json'
    if ui_result.exists():result['ui']=json.loads(ui_result.read_text())
    elif ui:
        interrupted=reason and (reason.startswith('aborted_guard') or reason in ('ui_unresponsive_10s','stage_timeout'))
        result['ui']=dict(status='terminated_by_test_guard' if interrupted else 'crashed' if ui.returncode is not None and ui.returncode<0 else 'worker_error',returncode=ui.returncode)
    else:result['ui']=None
    if ui and result['ui']:
        result['ui']['process_returncode']=ui.returncode
        if ui.returncode and not (ui.returncode==2 and result['ui']['status']=='capacity_rejected'):
            if reason=='completed':result['ui']['status']='crashed' if ui.returncode<0 else 'worker_error'
    if result['ui'] and result['ui']['status'] in ('crashed','worker_error') and reason=='completed':reason=result['ui']['status']
    if args.video and video_port is None and result['ui']:result['ui']['video_check']='blocked_video_preflight'
    result.update(status=reason,vm_resources=summary(samples),process_events=events,jetson=remote_result,
                  jetson_check='not_requested' if args.target=='ui' else 'blocked_ssh' if not remote else 'attempted',
                  duration_seconds=time.monotonic()-start)
    if peer and peer['errors']:result['jetson_ssh_diagnostics']=peer['errors']
    write_json(path/'result.json',result);return result


def report(output,plan,stages,connection_error=None):
    rows=[];indoor_cpu={};indoor_rss={}
    for s in stages:
        if s['indoor_reference']:
            indoor_cpu[s['cpu_duty_per_worker']]=(s['vm_resources']['cpu_percent'] or {}).get('mean')
            indoor_rss[s['cpu_duty_per_worker']]=(s.get('ui') or {}).get('ui_peak_rss_mb') or max((p['peak_rss_mb'] for p in s['vm_resources'].get('process_peaks',[]) if p['executable']=='stress_test.ui_worker'),default=0)
    for stage in stages:
        ui=stage.get('ui') or {};video=ui.get('video') or {};nav=(stage.get('jetson') or {}).get('nav') or {}
        attempts=nav.get('attempts',[])
        ui_rss=ui.get('ui_peak_rss_mb') or max((p['peak_rss_mb'] for p in stage['vm_resources'].get('process_peaks',[]) if p['executable']=='stress_test.ui_worker'),default=None)
        cpu=(stage['vm_resources']['cpu_percent'] or {}).get('mean');base_cpu=indoor_cpu.get(stage['cpu_duty_per_worker']);base_rss=indoor_rss.get(stage['cpu_duty_per_worker'])
        rows.append(dict(case=stage['case'],factor=stage['factor'],cpu_duty=stage['cpu_duty_per_worker'],
            stage_status=stage['status'],ui_status=ui.get('status','not_tested'),
            vm_cpu_mean=cpu,vm_cpu_ratio_vs_indoor=cpu/base_cpu if cpu is not None and base_cpu else None,
            ui_peak_rss_mb=ui_rss,ui_rss_ratio_vs_indoor=ui_rss/base_rss if ui_rss is not None and base_rss else None,
            vm_available_mb_min=stage['vm_resources']['available_memory_mb_min'],
            gui_lag_p95_ms=(ui.get('gui_timer_lag_ms') or {}).get('p95'),
            camera_check=ui.get('video_check','not_tested'),camera_outages=len(ui.get('video_outages',[])),
            video_paint_fps=video.get('viewer_fps'),video_latency_p95_ms=(video.get('software_latency_ms') or {}).get('p95'),
            jetson_status=(stage.get('jetson') or {}).get('status',stage['jetson_check']),
            production_goal_aborts=((stage.get('jetson') or {}).get('production_observation') or {}).get('production_goal_aborts_delta'),
            ndt_check=nav.get('ndt_matching_check','not_tested'),planner_attempts=len(attempts),
            planner_failed=sum(a['status']!='succeeded' for a in attempts)))
    capacity=any(row['ui_status']=='capacity_rejected' for row in rows)
    faults=any(row['ui_status'] in ('crashed','worker_error','terminated_by_test_guard') or row['camera_check']=='interrupted' or row['planner_failed'] for row in rows)
    write_json(output/'report.json',dict(plan=plan,stages=stages,connection_error=connection_error,
        capacity_boundary_reached=capacity,faults_observed=faults,all_real_robot_navigation_verified=False,
        availability=dict(real_video_checked=any((s.get('ui') or {}).get('video_received') for s in stages),
            jetson_resources_measured=any((s.get('jetson') or {}).get('resources',{}).get('samples',0)>0 for s in stages),
            ndt_matching_measured=any(((s.get('jetson') or {}).get('nav') or {}).get('ndt_status_samples',0)>0 for s in stages)),
        limitations=['Synthetic capacity test is not outdoor navigation acceptance.',
                     'No NavigateToPose or production motion commands are sent.',
                     'No real camera assertion when no live video was received.',
                     'Without matching scan replay, NDT matching is not exercised.']))
    with (output/'summary.csv').open('w',newline='') as stream:
        if rows:
            writer=csv.DictWriter(stream,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
    text=['# Lite3 压力测试结果','', '室内对照；室外原图为 1 倍，最多 10 倍。扩展文件全部为 TEST_ONLY。','',
          '未发送真实底盘运动指令。GUI/规划器容量测试不能代替真实室外导航验收。','',
          '| 场景 | CPU附加占空比 | UI结果 | GUI卡顿P95(ms) | 视频检查 | Jetson |',
          '|---|---:|---|---:|---|---|']
    for row in rows:text.append('| %s | %s | %s | %s | %s | %s |'%(row['case'],row['cpu_duty'],row['ui_status'],row['gui_lag_p95_ms'],row['camera_check'],row['jetson_status']))
    if connection_error:text+=['','Jetson 阻塞：'+connection_error]
    text+=['','详细指标见 summary.csv 和 report.json；单级样本、异常与截图保存在各级目录。',
           'CPU duty 是每个附加负载进程的占空比，实际总 CPU 以采样值为准；缺失值不代表通过。']
    (output/'REPORT.md').write_text('\n'.join(text)+'\n')


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('command',choices=['plan','run','observe'])
    parser.add_argument('--indoor',type=Path,default=ROOT/'maps/factory/indoor_20261211_02.yaml')
    parser.add_argument('--outdoor',type=Path,default=ROOT/'maps/factory/lite3_outdoor.yaml')
    parser.add_argument('--levels',type=levels,default=levels('1-10'));parser.add_argument('--cpu-duty',type=duties,default=duties('0,50,75'))
    parser.add_argument('--cpu-workers',type=int,default=2);parser.add_argument('--seconds',type=float,default=60)
    parser.add_argument('--jetson-cpu-workers',type=int,default=2)
    parser.add_argument('--target',choices=['ui','jetson','both'],default='ui')
    parser.add_argument('--workload',choices=['map-and-cloud','cloud-only'],default='map-and-cloud')
    parser.add_argument('--video',action='store_true');parser.add_argument('--robot',default='ysc@10.119.1.171')
    parser.add_argument('--ros-domain',type=int,choices=range(90,100),default=96);parser.add_argument('--bag')
    parser.add_argument('--offscreen',action='store_true');parser.add_argument('--output',type=Path)
    parser.add_argument('--min-available-mb',type=float,default=1024);parser.add_argument('--max-temperature',type=float,default=85)
    args=parser.parse_args()
    def interrupt(*_):raise KeyboardInterrupt
    for sig in (signal.SIGTERM,signal.SIGHUP):signal.signal(sig,interrupt)
    if not 2<=args.seconds<=86400 or not 0<=args.cpu_workers<=min(32,os.cpu_count() or 1):parser.error('Invalid duration/worker count')
    if not 0<=args.jetson_cpu_workers<=32:parser.error('Invalid Jetson worker count')
    if not 512<=args.min_available_mb or not 50<=args.max_temperature<=90:parser.error('Invalid resource guard')
    if args.target=='jetson' and args.video:parser.error('--video requires the UI workload')
    os.umask(0o077);run_id='stress_'+time.strftime('%Y%m%d_%H%M%S')+'_'+uuid.uuid4().hex[:6]
    output=(args.output or ROOT/'results'/run_id).resolve();output.mkdir(parents=True,exist_ok=False)
    plan=make_plan(args.indoor,args.outdoor,args.levels);write_json(output/'plan.json',plan)
    write_json(output/'code_fingerprints.json',{p.name:sha256(p) for p in (ROOT/'stress_test').glob('*.py')})
    print('RESULTS='+str(output),flush=True)
    if args.command=='plan':
        for case in plan['cases']:print(case['label'],case['points'],'points',case['cells'],'cells',case['ui_map_expected'])
        return 0
    remote=None;connection_error=None;tunnel_process=None;video_port=None;stages=[];hashes={}
    try:
        if args.target!='ui' or args.command=='observe':
            candidate=Remote(args,run_id)
            try:candidate.check();remote=candidate
            except (OSError,RuntimeError,subprocess.SubprocessError) as error:
                connection_error=str(error);print('JETSON_BLOCKED='+connection_error,flush=True)
        if args.command=='observe':
            if not remote:write_json(output/'blocked.json',dict(reason=connection_error));return 2
            session=remote.start('stress_test.observe_worker',['--seconds',args.seconds],0);start=time.monotonic()
            with (output/'production_observer.jsonl').open('x') as stream:
                while time.monotonic()-start<args.seconds+30:
                    try:value=session['messages'].get(timeout=1);stream.write(json.dumps(value)+'\n');stream.flush()
                    except queue.Empty:
                        if session['process'].poll() is not None:break
            write_json(output/'observer_exit.json',dict(returncode=session['process'].poll(),errors=session['errors'],commands_sent=False))
            return 0 if session['process'].poll()==0 else 2
        if args.target!='ui' and remote is None:
            write_json(output/'blocked.json',dict(reason=connection_error,stage='jetson_preflight',pressure_started=False))
            report(output,plan,[],connection_error);return 2
        if args.video:
            try:
                from ui.video import ssh_setup
                from vision.scripts.ssh_stream import tunnel
                from vision.scripts.settings import read_config
                options,env=ssh_setup(args.robot)
                video_port,tunnel_process=tunnel(args.robot,None,read_config()["relay_port"],ssh_options=options,env=env)
                from ui.video_stream import LatestDecodedClient
                probe=LatestDecodedClient(video_port);probe.start();received=set();deadline=time.monotonic()+15
                try:
                    while time.monotonic()<deadline and len(received)<2:
                        packet=probe.take_latest()
                        if packet:received.add((packet['run_id'],packet['sequence']))
                        time.sleep(.05)
                finally:probe.close()
                if len(received)<2:raise RuntimeError('No updating real camera stream at baseline; no pressure applied')
            except Exception as error:
                print('VIDEO_UNAVAILABLE='+str(error),flush=True);write_json(output/'video_unavailable.json',dict(reason=str(error),pressure_started=False))
                report(output,plan,[],str(error));return 2
        original_files={Path(case['source'][key]) for case in plan['cases'] for key in ('yaml','image','pcd')}
        hashes={str(file):sha256(file) for file in original_files};write_json(output/'originals_before.json',hashes)
        for case in plan['cases']:
            remote_case=None;admission_rejection=None
            if remote:
                admitted,screen=remote.admit_case(case)
                if admitted:
                    dataset=output/('dataset_'+case['label'])
                    generate_case(case,dataset,need_pcd=True);remote_case=remote.upload_case(dataset)
                else:
                    admission_rejection=dict(type='result',status='resource_budget_rejected',screen=screen)
                    write_json(output/(case['label']+'_jetson_preflight.json'),admission_rejection)
            for duty in args.cpu_duty:
                name=case['label']+'_cpu'+str(duty).replace('.','_');print('STAGE='+name,flush=True)
                if args.target=='jetson' and not remote:
                    stages.append(dict(case=case['label'],factor=case['factor'],indoor_reference=case['reference'],cpu_duty_per_worker=duty,
                        status='blocked_ssh',ui=None,jetson=None,jetson_check='blocked_ssh',vm_resources=summary([])))
                else:
                    stage=run_stage(args,case,duty,output/name,video_port,remote,remote_case)
                    if admission_rejection:
                        stage['jetson']=admission_rejection;stage['jetson_check']='resource_budget_rejected'
                        write_json(output/name/'result.json',stage)
                    stages.append(stage)
                report(output,plan,stages,connection_error)
                if any(s['status'].startswith(('aborted_guard','jetson:aborted_guard','ui_unresponsive','crashed','worker_error','load_worker_exit','jetson:navigation_process_failure','jetson:factory_launch_exit','jetson:setup_error')) for s in stages):
                    print('STOPPED_AT_RESOURCE_OR_RESPONSIVENESS_LIMIT',flush=True);return 2
        after={str(file):sha256(file) for file in original_files}
        write_json(output/'originals_after.json',after);write_json(output/'original_integrity.json',dict(unchanged=hashes==after))
        if args.target!='ui' and remote is None:return 2
        return 1 if any((s.get('ui') or {}).get('status') in ('crashed','worker_error') for s in stages) else 0
    except KeyboardInterrupt:
        write_json(output/'interrupted.json',dict(reason='operator_interrupt'));return 130
    finally:
        if remote:remote.close()
        if tunnel_process:stop_owned(tunnel_process)
        if hashes and not (output/'original_integrity.json').exists():
            after={name:sha256(name) for name in hashes}
            write_json(output/'originals_after.json',after);write_json(output/'original_integrity.json',dict(unchanged=hashes==after))
        if stages:report(output,plan,stages,connection_error)


if __name__=='__main__':raise SystemExit(main())
