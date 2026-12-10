#!/usr/bin/env python3
"""Queue a small approved receiver action to the sole serial owner."""
import argparse
import json
import time
import uuid
from pathlib import Path
from storage import atomic_json


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('action',choices=['probe','enable','restore','raw-on','raw-off'])
    ap.add_argument('--runtime',default='/run/lite3-rtk')
    args=ap.parse_args()
    base=Path(args.runtime)
    request={'action':args.action}
    if args.action.startswith('raw-'):
        request=dict(action='raw',enabled=args.action=='raw-on')
    name=uuid.uuid4().hex+'.json'
    if not (base/'requests').is_dir():
        print('RTK 客户端未运行或运行目录不可用。')
        return 2
    if len(list((base/'requests').glob('*.json')))>=32:
        print('请求队列已满。')
        return 2
    atomic_json(str(base/'requests'/name),request)
    response=base/'responses'/name
    deadline=time.monotonic()+5
    while time.monotonic()<deadline:
        if response.exists():
            result=json.loads(response.read_text())
            print(json.dumps(result,ensure_ascii=False))
            return 0 if result.get('accepted') else 2
        time.sleep(0.1)
    print('客户端未确认请求；请检查服务日志。')
    return 2


if __name__=='__main__':
    raise SystemExit(main())
