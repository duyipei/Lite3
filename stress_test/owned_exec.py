"""Linux parent-death signal for owned test jobs, retained across exec."""
import ctypes
import os
import signal
import sys


def main():
    parent=int(sys.argv[1]);command=sys.argv[2:]
    if not command or parent<=1 or os.getppid()!=parent:raise SystemExit('Test controller no longer exists')
    libc=ctypes.CDLL(None,use_errno=True)
    if libc.prctl(1,signal.SIGINT,0,0,0)!=0:raise OSError(ctypes.get_errno(),'PR_SET_PDEATHSIG failed')
    if os.getppid()!=parent:raise SystemExit('Test controller disappeared during startup')
    os.execvpe(command[0],command,os.environ)


if __name__=='__main__':main()
