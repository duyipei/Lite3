"""Self-contained SSH endpoint for validated named directories only."""
import ctypes
import hashlib
import json
import os
from pathlib import Path
import re
import sys
import uuid
import yaml


def publish(root, mode, request):
    name, batch, files = (request[k] for k in ('name','batch','files'))
    if (not re.fullmatch('[a-zA-Z0-9][a-zA-Z0-9_-]{0,63}',name) or name=='lite3'
            or not re.fullmatch('factory_console_mapping_[a-zA-Z0-9_-]+',batch)
            or not root.is_dir() or root.resolve()!=root
            or set(files)!={name+'.'+ext for ext in ('pcd','pgm','yaml')}):
        raise ValueError('invalid destination')
    destination=root/name
    receipt=dict(name=name,batch=batch,files=files,path=str(destination))

    def verify(directory,complete):
        expected=set(files)
        if complete:
            expected.add('completed.json')
        if (directory.is_symlink() or not directory.is_dir()
                or {p.name for p in directory.iterdir()}!=expected):
            raise ValueError('destination already exists or incomplete')
        for filename,record in files.items():
            path=directory/filename
            if path.is_symlink() or not path.is_file() or path.stat().st_size!=record['bytes']:
                raise ValueError('invalid file '+filename)
            h=hashlib.sha256()
            with path.open('rb') as f:
                for block in iter(lambda:f.read(1048576),b''):
                    h.update(block)
            if h.hexdigest()!=record['sha256']:
                raise ValueError('hash mismatch '+filename)
        if yaml.safe_load((directory/(name+'.yaml')).read_text())['image']!=name+'.pgm':
            raise ValueError('wrong image')
        marker=directory/'completed.json'
        if complete and (marker.is_symlink() or json.loads(marker.read_text())!=receipt):
            raise ValueError('different batch')

    if os.path.lexists(destination) or mode=='inspect':
        verify(destination,True)
        return receipt
    if mode=='prepare':
        stage=root/('.upload_'+uuid.uuid4().hex)
        stage.mkdir(mode=0o700)
        return dict(stage=stage.name)
    if mode!='commit' or not re.fullmatch(r'\.upload_[0-9a-f]{32}',request['stage']):
        raise ValueError('invalid stage')
    stage=root/request['stage']
    verify(stage,False)
    with (stage/'completed.json').open('x') as f:
        json.dump(receipt,f)
        f.flush()
        os.fsync(f.fileno())
    # Linux RENAME_NOREPLACE also protects a concurrently created empty directory.
    if ctypes.CDLL(None,use_errno=True).renameat2(-100,os.fsencode(stage),-100,os.fsencode(destination),1):
        raise OSError(ctypes.get_errno(),'atomic publish refused')
    verify(destination,True)
    return receipt


if __name__=='__main__':
    print(json.dumps(publish(Path('/home/ysc/lite_cog_ros2/system/map'),sys.argv[1],json.loads(sys.argv[2]))))
