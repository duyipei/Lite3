#!/usr/bin/env python3
"""Query live battery by copying status packets; never binds UDP 43897.

Uses existing private SSH/sudo authentication. Does not install services or
change capabilities. Factory motion_receiver continues to receive its packets.
"""
import argparse
import json
from pathlib import Path
import subprocess
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from ui.backend.console_battery import read_battery_pcap
from ui.backend.factory_console_model import validate_robot
from remote_access import ROOT,connection


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--robot',default='ysc@10.119.1.171',type=validate_robot)
    parser.add_argument('--seconds',type=int,choices=range(1,11),default=2)
    parser.add_argument('--pcap',type=Path,help='Decode a saved capture offline; no SSH')
    args=parser.parse_args()
    if args.pcap:
        data=args.pcap.read_bytes()
    else:
        password=ROOT/'recovery/private/ssh_password'
        if not password.is_file():parser.error('缺少现有安全认证文件；未修改权限或尝试其他认证')
        ssh,env=connection()
        remote=("sudo -S -p '' -- timeout %d /usr/sbin/tcpdump -i eth0 -p -U -n -s 512 -w - "
                "'udp and src host 192.168.1.120 and dst port 43897 and udp[8:4] = 0x01090000'")%args.seconds
        result=subprocess.run(ssh+['-o','ServerAliveInterval=3','-o','ServerAliveCountMax=2',args.robot,remote],
            input=password.read_bytes().rstrip(b'\r\n')+b'\n',stdout=subprocess.PIPE,stderr=subprocess.PIPE,
            env=env,start_new_session=True,timeout=args.seconds+15)
        if result.returncode not in (0,124):raise RuntimeError('只读电量查询失败：'+result.stderr.decode(errors='replace')[-500:])
        data=result.stdout
    samples=read_battery_pcap(data)
    if not samples:raise RuntimeError('没有匹配当前已审查协议的电量数据；不猜测偏移或电量值')
    print(json.dumps({'source':'factory_udp_2305_battery_level','live_query':args.pcap is None,
        'samples':len(samples),'first':samples[0],'latest':samples[-1],
        'udp_port_bound':False,'motion_commands_sent':False},ensure_ascii=False,indent=2))


if __name__=='__main__':
    try:main()
    except (OSError,ValueError,RuntimeError,subprocess.TimeoutExpired) as error:raise SystemExit(str(error))
