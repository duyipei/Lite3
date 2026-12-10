#!/usr/bin/env python3
"""Read-only dashboard/history. No serial access and no RTK service dependency."""
import argparse
import datetime as dt
import json
import math
import os
import sys
import time
from collections import Counter
from pathlib import Path


def load_snapshot(path):
    out=json.loads(Path(path).read_text())
    boot=Path('/proc/sys/kernel/random/boot_id').read_text().strip()
    age=time.monotonic()-out.get('snapshot_monotonic_s',-1e12)
    alive=out.get('boot_id')==boot and 0<=age<=max(5,out.get('sample_period_s',1)*3)
    out['snapshot_age_s']=round(age,2) if out.get('boot_id')==boot else None
    out['client_snapshot_fresh']=alive
    if not alive:
        out.update(position_valid=False,data_valid=False,heading_valid=False,pitch_valid=False,
                   body_yaw_valid=False,caster_connected=False,fix_type='NO_FIX',
                   ntrip_state='STALE_SNAPSHOT')
        for key in ('latitude_deg','longitude_deg','altitude_msl_m','ellipsoid_height_m',
                    'geoid_separation_m','heading_deg','pitch_deg','baseline_yaw_enu_rad',
                    'body_yaw_enu_rad','sigma_lat_m','sigma_lon_m','sigma_alt_m',
                    'horizontal_std_rss_m','vertical_std_m','position_covariance_enu_m2'):
            out[key]=None
    else:
        limit=out.get('data_stale_after_s',4)
        if (out.get('position_age_s') or 0)+age>limit or (out.get('measurement_progress_age_s') or 0)+age>limit:
            out.update(position_valid=False,data_valid=False,fix_type='NO_FIX',stale=True)
            for key in ('latitude_deg','longitude_deg','altitude_msl_m','ellipsoid_height_m',
                        'geoid_separation_m','sigma_lat_m','sigma_lon_m','sigma_alt_m',
                        'horizontal_std_rss_m','vertical_std_m','position_covariance_enu_m2'):
                out[key]=None
        if (out.get('heading_age_s') or 0)+age>limit:
            out.update(heading_valid=False,pitch_valid=False,body_yaw_valid=False)
            for key in ('heading_deg','heading_std_deg','pitch_deg','baseline_yaw_enu_rad','body_yaw_enu_rad'):
                out[key]=None
    return out


def display(d):
    def value(key,unit='',digits=3):
        x=d.get(key)
        if x is None:
            return '不可用'
        return (('%.'+str(digits)+'f')%x if isinstance(x,(float,int)) else str(x))+unit
    rows=[
        '================ Lite3 RTK 实时定位 ================',
        '定位状态：'+str(d.get('fix_type','NO_FIX')),
        '千寻连接：'+('已认证连接' if d.get('caster_connected') else '未连接')+' / '+str(d.get('ntrip_state')),
        '串口状态：'+('已打开' if d.get('serial_connected') and d.get('client_snapshot_fresh') else '未连接或客户端快照过期'),
        '经度：'+value('longitude_deg',' °',11),
        '纬度：'+value('latitude_deg',' °',11),
        '海拔 H：'+value('altitude_msl_m',' m',4),
        '大地水准面差 N：'+value('geoid_separation_m',' m',4),
        '椭球高 h=H+N：'+value('ellipsoid_height_m',' m',4),
        '双天线航向：'+value('heading_deg',' °',4)+' / 有效='+str(bool(d.get('heading_valid'))),
        '航向解算：'+str(d.get('heading_solution_status') or '不可用')+' / '+str(d.get('heading_solution_type') or '不可用'),
        '航向标准差：'+value('heading_std_deg',' °',4)+'；基线：'+value('baseline_length_m',' m',4),
        '基线俯仰：'+value('pitch_deg',' °',4)+' / 有效='+str(bool(d.get('pitch_valid'))),
        '基线 ENU yaw：'+value('baseline_yaw_enu_rad',' rad',5)+'；机身 yaw：'+value('body_yaw_enu_rad',' rad',5),
        '运动航迹角：'+value('course_over_ground_deg',' °',4)+'（独立于双天线航向）',
        '水平标准差 RSS：'+value('horizontal_std_rss_m',' m',4)+'；垂直标准差：'+value('vertical_std_m',' m',4),
        'σ纬/经/高：'+'/'.join(value(x,' m',4) for x in ('sigma_lat_m','sigma_lon_m','sigma_alt_m')),
        '精度来源：'+str(d.get('accuracy_source') or '不可用')+'（接收机估计，非外部实测误差）',
        '参与定位卫星：'+value('satellites_used','',0)+'；跟踪：'+value('satellites_tracked','',0),
        'HDOP：'+value('hdop')+'；PDOP：'+value('pdop')+'；VDOP：'+value('vdop'),
        '差分龄期：'+value('diff_age_s',' s',1),
        'RTCM 收到/有效/写入：'+'/'.join(value(x,' B',0) for x in ('rtcm_bytes_received','rtcm_valid_bytes_received','rtcm_bytes_written')),
        '最近有效 RTCM：'+str(d.get('last_rtcm_received_at') or '不可用'),
        'GGA 上传：'+value('gga_upload_count',' 次',0)+'；最近：'+str(d.get('last_gga_uploaded_at') or '不可用'),
        'GNSS 时间：'+str(d.get('gnss_time') or '完整日期不可用')+'；UTC 时分秒：'+str(d.get('gnss_utc_tod') or '不可用'),
        '本地接收时间：'+str(d.get('position_received_at') or '不可用'),
        '系统减 GNSS：'+value('system_minus_gnss_s',' s')+'；时间一致='+str(d.get('clock_consistent_with_gnss')),
        '最近快照：'+str(d.get('timestamp'))+'；快照年龄：'+value('snapshot_age_s',' s',1),
        '定位有效：'+str(bool(d.get('position_valid')))+'；持久化正常：'+str(bool(d.get('persistence_ok'))),
        '显示小数位数不代表定位精度；所有时间带 Z 的为 UTC。',
        '====================================================']
    return '\n'.join(rows)


def timestamp(text):
    value=dt.datetime.fromisoformat(text.replace('Z','+00:00'))
    if value.tzinfo is None:
        value=value.replace(tzinfo=dt.timezone.utc)
    return value.timestamp()


def records(logdir,stem):
    for path in Path(logdir).glob(stem+'.jsonl*'):
        if not path.is_file() or not (path.name==stem+'.jsonl' or path.suffix[1:].isdigit()):
            continue
        with path.open() as stream:
            for line in stream:
                try:
                    yield json.loads(line)
                except ValueError:
                    continue  # a power-loss-truncated final record does not hide prior records


def history(args):
    start=timestamp(args.since) if args.since else -float('inf')
    end=timestamp(args.until) if args.until else float('inf')
    def within(row):
        try:
            return start<=timestamp(row.get('gnss_time') if args.time_basis=='gnss' else row['timestamp'])<end
        except (ValueError,TypeError,KeyError):
            return False
    counts=Counter()
    diff,sats=[],[]
    first,last=None,None
    valid=0
    shown=0
    for row in records(args.logdir,'positions'):
        if not within(row):
            continue
        ok=bool(row.get('position_valid'))
        fix=row.get('fix_type','NO_FIX') if ok else 'NO_FIX'
        counts[fix]+=1
        valid+=int(ok)
        when=row['timestamp']
        first=when if first is None or when<first else first
        last=when if last is None or when>last else last
        if row.get('diff_age_s') is not None:
            diff.append(row['diff_age_s'])
        if row.get('satellites_used') is not None:
            sats.append(row['satellites_used'])
        if args.records and (not args.fixed_only or fix=='RTK_FIXED') and shown<args.limit:
            print(json.dumps(row,ensure_ascii=False))
            shown+=1
    events=Counter()
    # Event time is always local reception UTC; GNSS-based filtering has no event epoch.
    for row in records(args.logdir,'events'):
        try:
            in_range=start<=timestamp(row['timestamp'])<end
        except (ValueError,KeyError):
            in_range=False
        if in_range:
            events[row.get('event')]+=1
    total=sum(counts.values())
    def stats(values):
        if not values:
            return None
        s=sorted(values)
        return dict(n=len(s),min=s[0],mean=sum(s)/len(s),p95=s[max(0,math.ceil(len(s)*0.95)-1)],max=s[-1])
    out=dict(sample_count=total,valid_position_sample_count=valid,fix_counts=dict(counts),
             fixed_ratio_all_samples=counts['RTK_FIXED']/total if total else None,
             float_ratio_all_samples=counts['RTK_FLOAT']/total if total else None,
             fixed_ratio_valid_samples=counts['RTK_FIXED']/valid if valid else None,
             ratio_definition='sample counts; not time-weighted; client stopped intervals have no samples',
             first_timestamp=first,last_timestamp=last,differential_age_s=stats(diff),satellites_used=stats(sats),
             ntrip_retry_events=events['ntrip_retry'],ntrip_connections=events['ntrip_connected'],
             serial_disconnect_events=events['serial_disconnected'],events=dict(events),
             retained_log_directory=args.logdir,time_basis=args.time_basis,
             event_time_basis='system reception UTC',history_limited_by_rotation=True)
    if not args.records:
        print(json.dumps(out,ensure_ascii=False,indent=2))


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--snapshot',default='/run/lite3-rtk/latest.json')
    ap.add_argument('--once',action='store_true')
    ap.add_argument('--watch',action='store_true')
    ap.add_argument('--json',action='store_true')
    ap.add_argument('--history',action='store_true')
    ap.add_argument('--logdir',default='/var/log/lite3-rtk')
    ap.add_argument('--since',help='ISO 8601; no timezone means UTC')
    ap.add_argument('--until',help='exclusive ISO 8601 end')
    ap.add_argument('--time-basis',choices=['receive','gnss'],default='receive')
    ap.add_argument('--records',action='store_true')
    ap.add_argument('--fixed-only',action='store_true')
    ap.add_argument('--limit',type=int,default=20)
    args=ap.parse_args()
    if args.history:
        history(args)
        return 0
    once=args.once or (not args.watch and not sys.stdout.isatty())
    try:
        while True:
            try:
                data=load_snapshot(args.snapshot)
                rendered=json.dumps(data,ensure_ascii=False,indent=2) if args.json else display(data)
            except (OSError,ValueError):
                rendered='尚无可读的 RTK 快照。请检查 lite3-rtk-client.service。'
            if not once and sys.stdout.isatty():
                print('\033[2J\033[H',end='')
            print(rendered,flush=True)
            if once:
                return 0
            time.sleep(1)
    except KeyboardInterrupt:
        return 0


if __name__=='__main__':
    raise SystemExit(main())
