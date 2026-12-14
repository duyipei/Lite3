"""Dataset planning and bounded generation. Original maps are read-only."""
import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time

import numpy as np
import yaml

UI_MAX_CELLS=16*1024*1024
ROOT=Path(__file__).resolve().parents[1]


def write_json(path,value):
    path=Path(path);temporary=path.with_name(path.name+'.tmp')
    temporary.write_text(json.dumps(value,indent=2,ensure_ascii=False,allow_nan=False));temporary.replace(path)


def pcd_info(path):
    path=Path(path).resolve(strict=True);header={}
    with path.open('rb') as stream:
        for _ in range(64):
            raw=stream.readline(8192)
            if not raw or len(raw)>=8192:raise ValueError('Invalid PCD header')
            line=raw.decode('ascii').strip()
            if line and not line.startswith('#'):
                key,_,value=line.partition(' ');header[key]=value.split()
            if line.startswith('DATA '):break
        else:raise ValueError('PCD header too long')
        offset=stream.tell()
    if header.get('DATA')!=['binary']:raise ValueError('Only audited binary PCD is supported')
    fields=header['FIELDS'];sizes=list(map(int,header['SIZE']));types=header['TYPE']
    counts=list(map(int,header.get('COUNT',['1']*len(fields))))
    if not len(fields)==len(sizes)==len(types)==len(counts):raise ValueError('Invalid PCD fields')
    formats=[];offsets=[];at=0
    for field,size,typ,count in zip(fields,sizes,types,counts):
        if typ not in ('F','I','U') or size not in (1,2,4,8) or count<1:raise ValueError('Unsupported PCD type')
        kind={'F':'f','I':'i','U':'u'}[typ];fmt='<'+kind+str(size)
        formats.append(fmt if count==1 else (fmt,(count,)));offsets.append(at);at+=size*count
    points=int(header['POINTS'][0])
    if points<1 or path.stat().st_size!=offset+points*at:raise ValueError('Truncated or unexpected PCD payload')
    if not {'x','y','z'}.issubset(fields):raise ValueError('PCD has no XYZ')
    dtype=np.dtype({'names':fields,'formats':formats,'offsets':offsets,'itemsize':at})
    if any(dtype.fields[k][0].kind!='f' or dtype.fields[k][0].shape for k in ('x','y','z')):
        raise ValueError('XYZ must be float scalars')
    return dict(path=str(path),header=header,offset=offset,points=points,point_step=at,bytes=path.stat().st_size,dtype=dtype)


def describe_map(path):
    from PIL import Image
    path=Path(path).resolve(strict=True);meta=yaml.safe_load(path.read_text())
    image=Path(meta['image']);image=image if image.is_absolute() else path.parent/image
    with Image.open(image) as im:
        width,height=im.size
        if im.mode!='L':raise ValueError('Expected grayscale map')
    info=pcd_info(path.with_suffix('.pcd'))
    return dict(yaml=str(path),image=str(image.resolve()),pcd=info['path'],points=info['points'],
                point_step=info['point_step'],pcd_bytes=info['bytes'],width=width,height=height,
                cells=width*height,resolution=float(meta['resolution']),origin=meta['origin'])


def make_plan(indoor,outdoor,levels):
    reference=describe_map(indoor);baseline=describe_map(outdoor)
    cases=[dict(label='indoor_reference',factor=1,reference=True,source=reference)]
    cases += [dict(label='outdoor_x%02d'%n,factor=n,reference=False,source=baseline) for n in levels]
    for case in cases:
        source=case['source'];n=case['factor']
        case.update(points=source['points']*n,cells=source['cells']*n,width=source['width']*n,
            height=source['height'],raw_pcd_bytes=source['points']*n*source['point_step'],
            relative_to_indoor_points=source['points']*n/reference['points'],
            ui_map_expected='loadable' if source['cells']*n<=UI_MAX_CELLS else 'capacity_rejected',
            # Screening estimates, not an NDT memory guarantee. Runtime guard still applies.
            ndt_memory_screen_bytes=source['points']*n*source['point_step']*8)
    return dict(test_only=True,baseline='outdoor',indoor_reference=reference,outdoor_baseline=baseline,
                ui_cell_limit=UI_MAX_CELLS,tiling='translated horizontal tiles; scale unchanged',cases=cases)


def virtual_cloud(case,scan_index=0,limit=4000):
    """Same bounded display sampling as the adapter; never allocate N full maps.

    Does NOT benchmark ROS deserialization/full cloud transport or NDT indexing.
    """
    info=pcd_info(case['source']['pcd']);n=case['factor'];total=info['points']*n
    data=np.memmap(info['path'],mode='r',dtype=info['dtype'],offset=info['offset'],shape=(info['points'],))
    indices=np.linspace(0,total-1,min(total,limit),dtype=np.int64)
    base=indices%info['points'];tile=indices//info['points']
    xyz=np.column_stack([data[k][base] for k in ('x','y','z')]).astype('<f4')
    distance=case['source']['width']*case['source']['resolution'];yaw=float(case['source']['origin'][2])
    xyz[:,0]+=tile*distance*math.cos(yaw);xyz[:,1]+=tile*distance*math.sin(yaw)
    return xyz[np.isfinite(xyz).all(axis=1)&(np.abs(xyz)<10000).all(axis=1)]


def generate_case(case,output,need_pcd=False):
    from PIL import Image
    """Only new TEST_ONLY folders; streamed PCD translation avoids voxel dedup."""
    output=Path(output);output.mkdir(parents=True,exist_ok=False)
    write_json(output/'TEST_ONLY.json',case)
    source=case['source'];n=case['factor'];meta=yaml.safe_load(Path(source['yaml']).read_text())
    with Image.open(source['image']) as im:pixels=np.array(im,dtype=np.uint8)
    # PGM is top-down. Tiles follow rotated map X, preserving the original tile.
    with (output/'map.pgm').open('xb') as stream:
        stream.write(('P5\n%d %d\n255\n'%(pixels.shape[1]*n,pixels.shape[0])).encode())
        for row in pixels:stream.write(row.tobytes()*n)
    meta['image']='map.pgm';(output/'map.yaml').write_text(yaml.safe_dump(meta,sort_keys=False))
    if need_pcd:
        info=pcd_info(source['pcd']);required=case['raw_pcd_bytes']+512*1024**2
        if shutil.disk_usage(output).free<required:raise ValueError('Insufficient disk reserve for PCD')
        data=np.memmap(info['path'],mode='r',dtype=info['dtype'],offset=info['offset'],shape=(info['points'],))
        header=dict(info['header']);header.update(WIDTH=[str(case['points'])],HEIGHT=['1'],POINTS=[str(case['points'])])
        yaw=float(source['origin'][2]);distance=source['width']*source['resolution']
        with (output/'map.pcd').open('xb') as stream:
            stream.write(b'# TEST_ONLY synthetic map; NEVER install as a production map\n')
            for key,value in header.items():stream.write((key+' '+' '.join(value)+'\n').encode())
            for tile in range(n):
                for start in range(0,info['points'],65536):
                    chunk=data[start:start+65536].copy()
                    chunk['x']+=tile*distance*math.cos(yaw);chunk['y']+=tile*distance*math.sin(yaw)
                    stream.write(chunk.tobytes())
    return output/'map.yaml'


class Resources:
    def __init__(self):self.previous=None;self.process_previous={};self.clock_ticks=os.sysconf('SC_CLK_TCK')

    def sample(self,watch=True):
        now=time.monotonic();cpus={l.split()[0]:list(map(int,l.split()[1:9])) for l in Path('/proc/stat').read_text().splitlines() if l.startswith('cpu')}
        usage={}
        if self.previous:
            for key,values in cpus.items():
                previous=self.previous[1].get(key,values);delta=[a-b for a,b in zip(values,previous)];total=sum(delta)
                usage[key]=100*(total-sum(delta[3:5]))/total if total>0 else 0.
        self.previous=(now,cpus)
        memory={l.split(':')[0]:int(l.split()[1])*1024 for l in Path('/proc/meminfo').read_text().splitlines() if l.startswith(('MemTotal:','MemAvailable:','SwapTotal:','SwapFree:'))}
        processes=[];new={}
        if watch:
            programs={'hdl_localization_composition','planner_server','controller_server','bt_navigator','map_server','lifecycle_manager','run_mapping_online'}
            for directory in Path('/proc').iterdir():
                if not directory.name.isdigit():continue
                try:
                    args=[s.decode(errors='replace') for s in (directory/'cmdline').read_bytes().split(b'\0') if s]
                    if not args:continue
                    module=next((a for a in args if a.startswith('stress_test.')),None)
                    if not (module or Path(args[0]).name in programs or any(Path(a).name in ('detector_node.py','ui_worker.py','nav_probe.py') for a in args) or any(args[i:i+2]==['-m','ui.app'] for i in range(len(args)-1))):continue
                    raw=(directory/'stat').read_text();fields=raw[raw.rfind(')')+2:].split();ticks=int(fields[11])+int(fields[12]);identity=directory.name+':'+fields[19]
                    previous=self.process_previous.get(identity);percent=(ticks-previous[1])/self.clock_ticks/(now-previous[0])*100 if previous else None
                    rss=int(fields[21])*os.sysconf('SC_PAGE_SIZE');new[identity]=(now,ticks)
                    status=(directory/'status').read_text().splitlines()
                    hwm=next((int(line.split()[1])*1024 for line in status if line.startswith('VmHWM:')),rss)
                    processes.append(dict(identity=identity,pid=int(directory.name),ppid=int(fields[1]),name=Path(args[0]).name,executable=module or (Path(args[0]).name if Path(args[0]).name in programs else next((Path(a).name for a in args if a.endswith('.py')),'ui.app')),rss_bytes=rss,hwm_bytes=hwm,cpu_one_core_percent=percent))
                except (OSError,ValueError):continue
        self.process_previous=new;temperatures=[]
        for path in Path('/sys/class/thermal').glob('thermal_zone*/temp'):
            try:
                value=float(path.read_text())/1000
                if 0<value<150:temperatures.append(value)
            except (OSError,ValueError):pass
        gpu=None
        for path in [Path('/sys/devices/gpu.0/load'),Path('/sys/devices/platform/17000000.gv11b/load')]:
            try:gpu=float(path.read_text())/10;break
            except (OSError,ValueError):pass
        return dict(monotonic=now,wall_time=time.time(),cpu_percent=usage,memory_bytes=memory,
                    max_temperature_c=max(temperatures) if temperatures else None,gpu_load_percent=gpu,processes=processes)


def guard_reason(sample,min_available_mb=1024,max_temperature=85):
    if sample['memory_bytes'].get('MemAvailable',0)<min_available_mb*1024**2:return 'memory_reserve'
    temperature=sample.get('max_temperature_c')
    if temperature is not None and temperature>=max_temperature:return 'temperature_limit'
    return None


def descendant(pid,ancestor):
    for _ in range(20):
        if pid==ancestor:return True
        if pid<=1:return False
        try:
            raw=Path('/proc',str(pid),'stat').read_text();pid=int(raw[raw.rfind(')')+2:].split()[1])
        except (OSError,ValueError):return False
    return False


def stop_owned(process,grace=5):
    if process is None or process.poll() is not None:return
    # Only Popen children started in their own session; never kill factory PIDs.
    if os.getpgid(process.pid)!=process.pid:raise ValueError('Refusing to signal an unowned process group')
    os.killpg(process.pid,signal.SIGINT)
    try:process.wait(timeout=grace)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid,signal.SIGTERM)
        try:process.wait(timeout=2)
        except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait(timeout=2)


def summary(samples):
    def distribution(values):
        return {k:float(v) for k,v in zip(('mean','p95','max'),[np.mean(values),np.percentile(values,95),max(values)])} if values else None
    per_process={}
    for sample in samples:
        for p in sample['processes']:
            item=per_process.setdefault(p['identity'],dict(pid=p['pid'],executable=p['executable'],scope=p.get('scope'),peak_rss_mb=0.,cpu_one_core_percent_peak=None))
            item['peak_rss_mb']=max(item['peak_rss_mb'],p.get('hwm_bytes',p['rss_bytes'])/1024**2)
            if p['cpu_one_core_percent'] is not None:item['cpu_one_core_percent_peak']=max(item['cpu_one_core_percent_peak'] or 0,p['cpu_one_core_percent'])
    return dict(samples=len(samples),process_peaks=list(per_process.values()),cpu_percent=distribution([s['cpu_percent']['cpu'] for s in samples if 'cpu' in s['cpu_percent']]),
                available_memory_mb_min=min((s['memory_bytes']['MemAvailable']/1024**2 for s in samples),default=None),
                max_temperature_c=max((s['max_temperature_c'] for s in samples if s['max_temperature_c'] is not None),default=None),
                gpu_percent=distribution([s['gpu_load_percent'] for s in samples if s['gpu_load_percent'] is not None]))
