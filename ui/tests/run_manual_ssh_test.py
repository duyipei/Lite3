"""VM runner for the isolated zero-only manual heartbeat SSH regression."""
import json
from pathlib import Path
import select
import shlex
import subprocess
import time

from scripts.remote_access import connection


def main():
    root=Path(__file__).resolve().parents[2]
    metadata=json.loads((root/'results/manual_heartbeat_current.json').read_text())
    remote=metadata['remote_release'];ssh,env=connection()
    peer=root/'ui/tests/isolated_manual_ssh.py'
    upload=subprocess.run(ssh+['ysc@10.119.1.171','umask 077; cat > '+shlex.quote(remote+'/isolated_manual_ssh.py')],
                          input=peer.read_bytes(),env=env,start_new_session=True,timeout=20,capture_output=True)
    upload.check_returncode();results=[]
    for mode in ('baseline','worker'):
        command=('source /opt/ros/foxy/setup.bash >/dev/null; exec env ROS_DOMAIN_ID=96 '
                 'ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp '
                 'OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 '
                 'python3 -u '+shlex.quote(remote+'/isolated_manual_ssh.py')+' '+shlex.quote(remote)+' '+mode)
        process=subprocess.Popen(ssh+['ysc@10.119.1.171',command],stdin=subprocess.PIPE,stdout=subprocess.PIPE,
                                 stderr=subprocess.PIPE,env=env,start_new_session=True,bufsize=0)
        buffer=bytearray();latest=None;seq=0;last=0.;events=[];started=time.monotonic();result=None
        try:
            while time.monotonic()-started<40:
                now=time.monotonic()
                if select.select([process.stdout],[],[],.01)[0]:
                    data=process.stdout.read(65536)
                    if not data:break
                    buffer.extend(data)
                    while b'\n' in buffer:
                        line,_,tail=buffer.partition(b'\n');buffer=bytearray(tail)
                        try:event=json.loads(line)
                        except ValueError:continue
                        events.append(event)
                        if event.get('manual_token'):latest=event
                        elif event.get('phase')=='disabled':latest=None
                        if event.get('event')=='result':result=event;break
                if result:break
                if latest and now-last>=.1:
                    seq+=1;last=now
                    packet=dict(op='manual_drive',arm_id=latest['arm_id'],manual_token=latest['manual_token'],sequence=seq,x=0.,yaw=0.)
                    process.stdin.write((json.dumps(packet)+'\n').encode())
            if not result:raise RuntimeError('Isolated test did not return a result')
            result['events']=[e for e in events if not e.get('manual_token') and e.get('event')!='result']
            results.append(result)
            print(json.dumps(result,ensure_ascii=False),flush=True)
        finally:
            process.stdin.close()
            try:process.wait(timeout=5)
            except subprocess.TimeoutExpired:process.terminate();process.wait(timeout=3)
            stderr=process.stderr.read().decode(errors='replace')
            if stderr:print('isolated peer stderr: '+stderr[-1500:],flush=True)
    output=root/'results'/('manual_heartbeat_'+metadata['tag']);output.mkdir(exist_ok=True)
    (output/'isolated_ssh_results.json').write_text(json.dumps(results,ensure_ascii=False,indent=2))
    assert results[0]['counts']['accepted']>0 and results[0]['counts']['accepted']<25,results[0]
    assert results[1]['counts']['accepted']>=50 and not results[1]['failures'],results[1]
    assert not results[1]['unexpected_exit'],results[1]
    assert results[1]['reason']=='隔离测试正常结束',results[1]
    assert len(results[1]['simulated_maintenance_stalls_ms'])>=3,results[1]
    print('PASS: baseline stalled; independent worker sustained SSH heartbeats; hardware output disabled.')


if __name__=='__main__':main()
