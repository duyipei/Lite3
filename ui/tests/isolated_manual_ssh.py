"""SSH peer: ZERO commands only in domain 96 /lite3_test/, no hardware output.

Compare executor-bound baseline with independent heartbeat worker under an
explicitly simulated 650ms maintenance stall. stdin/stdout are JSON over SSH.
"""
import importlib.util
import json
import os
from pathlib import Path
import queue
import sys
import threading
import time


def main():
    assert os.environ.get('ROS_DOMAIN_ID')=='96'
    assert os.environ.get('ROS_LOCALHOST_ONLY')=='1'
    root=Path(sys.argv[1]);mode=sys.argv[2]
    path=root/('baseline' if mode=='baseline' else 'backend')/'console_manual.py'
    spec=importlib.util.spec_from_file_location('console_manual',path)
    module=importlib.util.module_from_spec(spec);sys.modules['console_manual']=module;spec.loader.exec_module(module)
    os.environ['LITE3_MANUAL_TEST_TOPIC']='/lite3_test/manual_cmd_vel'
    os.environ['LITE3_MANUAL_TEST_LOCK']=str(root/('test_'+mode+'.lock'))
    supervisor=module.ManualSupervisor(**({'log_dir':root/'test_logs'} if mode!='baseline' else {}))
    stop=threading.Event();incoming=queue.Queue(maxsize=1);write_lock=threading.Lock();failures=[]
    counts={'accepted':0,'challenges':0};gaps=[];last=[None];stalls=[]

    def emit(event):
        if event.get('manual_token'):counts['challenges']+=1
        with write_lock:print(json.dumps(event),flush=True)

    def handle(command):
        # The receiver cannot request movement even inside the isolated domain.
        command['x']=command['y']=command['yaw']=0.
        supervisor.drive(command);now=time.monotonic();counts['accepted']+=1
        if last[0] is not None:gaps.append(now-last[0])
        last[0]=now

    def failed(command,error):
        failures.append(str(error));supervisor.stop(str(error))

    worker=module.ManualWorker(supervisor,handle,emit,failed,stop) if mode!='baseline' else None

    def reader():
        for line in sys.stdin:
            command=json.loads(line)
            if worker:worker.submit(command)
            else:
                try:incoming.put_nowait(command)
                except queue.Full:
                    try:incoming.get_nowait()
                    except queue.Empty:pass
                    incoming.put_nowait(command)
        stop.set()

    supervisor.start();threading.Thread(target=reader,daemon=True).start()
    worker_thread=threading.Thread(target=worker.run,daemon=True) if worker else None
    if worker_thread:worker_thread.start()
    started=time.monotonic();armed=None;next_stall=None;unexpected_exit=False
    try:
        while time.monotonic()-started<25 and not stop.is_set():
            if not worker:
                try:command=incoming.get_nowait()
                except queue.Empty:command=None
                if command:
                    try:handle(command)
                    except ValueError as error:failed(command,error)
                event=supervisor.poll()
                if event:emit(event)
            if supervisor.phase=='armed' and armed is None:
                armed=time.monotonic();next_stall=armed+1.2
            if next_stall and time.monotonic()>=next_stall and supervisor.phase=='armed':
                before=time.monotonic();time.sleep(.65);stalls.append(time.monotonic()-before)
                next_stall=time.monotonic()+1.2
            if armed and not supervisor.busy:unexpected_exit=True;break
            if armed and time.monotonic()-armed>7:break
            time.sleep(.01)
        # Stop via EOF of the guardian, still only the isolated test publisher.
        stop.set()
        if worker_thread:worker_thread.join(1)
        supervisor.stop('隔离测试正常结束')
        until=time.monotonic()+3
        while supervisor.busy and time.monotonic()<until:
            event=supervisor.poll()
            if event:emit(event)
            time.sleep(.02)
        emit(dict(event='result',mode=mode,test_only=True,physical_commands_sent=False,
                  topic=os.environ['LITE3_MANUAL_TEST_TOPIC'],ros_domain_id=96,
                  counts=counts,failures=failures,reason=supervisor.reason,
                  unexpected_exit=unexpected_exit,
                  max_drive_gap_ms=round(max(gaps or [0])*1000,2),
                  simulated_maintenance_stalls_ms=[round(t*1000,2) for t in stalls],
                  log_path=getattr(supervisor,'log_path','')))
    finally:stop.set();supervisor.close()


if __name__=='__main__':main()
