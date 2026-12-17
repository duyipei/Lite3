from pathlib import Path
import re,socket,subprocess,time

def tunnel(robot,key,remote_port,ssh_options=None,env=None,results_port=None):
    if not re.fullmatch(r'[A-Za-z0-9_.-]+@[A-Za-z0-9_.-]+',robot):raise ValueError('Invalid SSH user@host')
    with socket.socket() as reservation:
        reservation.bind(('127.0.0.1',0));port=reservation.getsockname()[1]
    command=['ssh','-N','-T']+(ssh_options if ssh_options is not None else [
        '-o','BatchMode=yes','-o','ConnectTimeout=5'])+[
        '-o','ServerAliveInterval=3','-o','ServerAliveCountMax=2','-o','ExitOnForwardFailure=yes',
        '-L','127.0.0.1:%d:127.0.0.1:%d'%(port,remote_port)]
    if results_port:
        with socket.socket() as other:
            other.bind(('127.0.0.1',0))
            result=other.getsockname()[1]
        if result==port:raise OSError('Duplicate ephemeral ports')
        command+=['-L','127.0.0.1:%d:127.0.0.1:%d'%(result,results_port)]
    if key:command+=['-i',str(Path(key).expanduser())]
    command.append(robot)
    process=subprocess.Popen(command,stdin=subprocess.DEVNULL,stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL,env=env,start_new_session=True)
    deadline=time.monotonic()+8
    try:
        while time.monotonic()<deadline:
            if process.poll() is not None:raise RuntimeError('SSH tunnel exited (%s)'%process.returncode)
            try:
                probe = socket.create_connection(('127.0.0.1', port), timeout=.1)
            except OSError:
                time.sleep(.1)
                continue
            # Local listen() can precede SSH channel readiness. Finish the existing
            # empty probe before the UI starts the relay midpoint clock handshake.
            with probe:
                probe.settimeout(max(.1, deadline-time.monotonic()))
                probe.shutdown(socket.SHUT_WR)
                if probe.recv(1):
                    raise RuntimeError('Unexpected video tunnel probe response')
            return ((port,result) if results_port else port),process
        raise TimeoutError('SSH tunnel startup timeout')
    except BaseException:
        process.terminate();process.wait(timeout=3);raise
