"""Bounded duty-cycle CPU load; never allocates large memory or uses CUDA."""
import argparse
import os
import signal
import time


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--duty',type=float,required=True);args=parser.parse_args()
    if not 0<args.duty<=90:parser.error('duty must be in (0,90] percent of one worker/core')
    os.nice(10);alive=[True];parent=os.getppid()
    for sig in (signal.SIGTERM,signal.SIGINT):signal.signal(sig,lambda *_:alive.__setitem__(0,False))
    value=1
    while alive[0] and os.getppid()==parent:
        start=time.monotonic();end=start+.1*args.duty/100
        while time.monotonic()<end and alive[0]:
            for _ in range(512):value=(value*1664525+1013904223)&0xffffffff
        time.sleep(max(0,start+.1-time.monotonic()))


if __name__=='__main__':main()
