"""Shared pinned-host SSH options for the independent console readers."""
import os
from pathlib import Path
from .backend.factory_console_model import validate_robot
from .transport import ROOT


def ssh_setup(robot,key=''):
    validate_robot(robot)
    options=['-F','/dev/null','-o','UserKnownHostsFile='+str(ROOT/'recovery/known_hosts'),
             '-o','StrictHostKeyChecking=yes','-o','ConnectTimeout=6','-o','NumberOfPasswordPrompts=1']
    env=os.environ.copy()
    if key:
        key=str(Path(key).expanduser())
        if not Path(key).is_file():raise ValueError('私钥路径不存在')
        options+=['-o','BatchMode=yes','-o','IdentitiesOnly=yes','-i',key]
    elif (ROOT/'recovery/private/ssh_password').is_file():
        env.update(SSH_ASKPASS=str(ROOT/'scripts/ssh_askpass.py'),SSH_ASKPASS_REQUIRE='force',
                   LITE3_SSH_ASKPASS='1',DISPLAY=env.get('DISPLAY') or ':0')
        options+=['-o','PubkeyAuthentication=no','-o','PreferredAuthentications=password']
    else:options+=['-o','BatchMode=yes']
    return options,env
