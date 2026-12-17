"""Legacy NVDEC/VIC/BGR processing, fed by shared RTSP access units."""
import socket
import time
import numpy as np
from stream import Decoder,units


class NvdecCapture:
    def __init__(self,config):
        self.decoder=Decoder(True)
        try:
            self.sock=socket.create_connection(('127.0.0.1',config['relay_port']),timeout=2)
            self.sock.settimeout(config['camera_open_timeout_ms']/1000)
            self.units=units(self.sock)
        except BaseException:
            self.decoder.close()
            raise
        self.timeout=config["camera_read_timeout_ms"]/1000
        self.last=time.monotonic()

    def read(self):
        if time.monotonic()-self.last>7:raise TimeoutError('NVDEC timeout')
        meta,data=next(self.units)
        decoded=self.decoder.push(meta,data)
        if decoded is None:return None
        self.meta,w,h,stride,pixels=decoded
        if self.meta is None:raise ValueError('NVDEC lost frame identifier')
        self.sock.settimeout(self.timeout)
        self.last=time.monotonic()
        return np.frombuffer(pixels,np.uint8).reshape(h,stride)[:,:w*3].reshape(h,w,3)

    def release(self):
        self.sock.close()
        self.decoder.close()
