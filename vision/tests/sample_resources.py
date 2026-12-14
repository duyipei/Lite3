"""Read-only /proc and tegrastats sampler, independent of the detector."""
import argparse,json,subprocess,time
from pathlib import Path


def cpu():
    return {l.split()[0]:list(map(int,l.split()[1:])) for l in Path('/proc/stat').read_text().splitlines() if l.startswith('cpu')}


def main():
    p=argparse.ArgumentParser();p.add_argument('--seconds',type=float,default=60);p.add_argument('--output',required=True);a=p.parse_args()
    out=Path(a.output);out.mkdir(parents=True,exist_ok=True);last=cpu();rows=[];start=time.monotonic_ns()
    log=(out/'tegrastats.log').open('wb');tegra=subprocess.Popen(['tegrastats','--interval','1000'],stdout=log,stderr=subprocess.STDOUT)
    try:
        while (time.monotonic_ns()-start)/1e9<a.seconds:
            time.sleep(1);current=cpu();usage={}
            for key,values in current.items():
                delta=[x-y for x,y in zip(values,last.get(key,values))];total=sum(delta[:8]);idle=sum(delta[3:5])
                usage[key]=100*(total-idle)/total if total else 0
            last=current;processes=[]
            for d in Path('/proc').iterdir():
                if not d.name.isdigit():continue
                try:
                    args=(d/'cmdline').read_bytes().split(b'\0')
                    if not any(v.endswith((b'detector_node.py',b'hdl_localization_composition',b'controller_server',b'planner_server',b'bt_navigator')) for v in args):continue
                    status=(d/'status').read_text().splitlines();rss=next((int(l.split()[1]) for l in status if l.startswith('VmRSS:')),0)
                    stat=(d/'stat').read_text();fields=stat[stat.rfind(')')+2:].split()
                    processes.append({'pid':int(d.name),'name':Path(args[0].decode(errors='replace')).name,'rss_kib':rss,'cpu_ticks':int(fields[11])+int(fields[12])})
                except OSError:pass
            memory={l.split(':')[0]:int(l.split()[1]) for l in Path('/proc/meminfo').read_text().splitlines() if l.startswith(('MemTotal:','MemAvailable:'))}
            row={'monotonic_ns':time.monotonic_ns(),'wall_ns':time.time_ns(),'cpu_percent':usage,'memory_kib':memory,'processes':processes}
            try:
                runtime=json.loads(Path('/home/ysc/lite3_vision/results/runtime.json').read_text())
                row['vision_status']=json.loads((Path(runtime['run_dir'])/'status.json').read_text())
            except (OSError,ValueError):pass
            try:row['gpu_load_percent']=int(Path('/sys/devices/gpu.0/load').read_text())/10
            except (OSError,ValueError):pass
            rows.append(row)
            (out/'resources_progress.json').write_text(json.dumps(row))
    finally:
        tegra.terminate()
        try:tegra.wait(timeout=3)
        except subprocess.TimeoutExpired:tegra.kill();tegra.wait()
        log.close();(out/'resources.json').write_text(json.dumps(rows,indent=2))


if __name__=='__main__':main()
