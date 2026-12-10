"""Private bounded durable JSONL logs and atomic current snapshot."""
import json
import os
import shutil
import time


def atomic_json(path, value):
    parent = os.path.dirname(path)
    tmp = path + '.tmp'
    data = (json.dumps(value,ensure_ascii=False,allow_nan=False,separators=(',',':'))+'\n').encode('utf-8')
    fd = os.open(tmp,os.O_WRONLY|os.O_CREAT|os.O_TRUNC|getattr(os,'O_NOFOLLOW',0),0o600)
    try:
        os.fchmod(fd,0o600)
        with os.fdopen(fd,'wb') as stream:
            stream.write(data)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(tmp,path)
        directory = os.open(parent,os.O_RDONLY|os.O_DIRECTORY)
        try:
            os.fsync(directory)
        finally:
            os.close(directory)
    except BaseException:
        try:
            os.unlink(tmp)
        except FileNotFoundError:
            pass
        raise


class JSONLog:
    def __init__(self,path,max_bytes,backups,minimum_free=128*1024*1024):
        self.path,self.max_bytes,self.backups = path,max_bytes,backups
        self.minimum_free = minimum_free
        self.stream = None
        self.disk_check_at = 0

    def append(self,value):
        data = (json.dumps(value,ensure_ascii=False,allow_nan=False,separators=(',',':'))+'\n').encode('utf-8')
        if len(data)>self.max_bytes:
            raise OSError('record exceeds log file limit')
        now = time.monotonic()
        if now>=self.disk_check_at:
            if shutil.disk_usage(os.path.dirname(self.path)).free < self.minimum_free:
                raise OSError('RTK log minimum free space reached')
            self.disk_check_at=now+10
        if self.stream is None:
            fd=os.open(self.path,os.O_WRONLY|os.O_APPEND|os.O_CREAT|getattr(os,'O_NOFOLLOW',0),0o600)
            os.fchmod(fd,0o600)
            self.stream=os.fdopen(fd,'ab',buffering=0)
        if os.fstat(self.stream.fileno()).st_size+len(data)>self.max_bytes:
            self.close()
            for i in range(self.backups,0,-1):
                source=self.path if i==1 else self.path+'.'+str(i-1)
                target=self.path+'.'+str(i)
                if os.path.exists(source):
                    os.replace(source,target)
            if self.backups==0:
                fd=os.open(self.path,os.O_WRONLY|os.O_TRUNC|getattr(os,'O_NOFOLLOW',0))
                os.close(fd)
            fd=os.open(self.path,os.O_WRONLY|os.O_CREAT|os.O_APPEND|getattr(os,'O_NOFOLLOW',0),0o600)
            self.stream=os.fdopen(fd,'ab',buffering=0)
        self.stream.write(data)
        os.fsync(self.stream.fileno())

    def close(self):
        if self.stream is not None:
            self.stream.close()
            self.stream=None
