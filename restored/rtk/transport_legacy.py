"""Transport framing and NTRIP handshake retained from the audited deployed client.
No serial device is opened in this module.
"""
import base64
import socket
import ssl
import time
RUNNING = True

def crc24q(data):
    crc = 0
    for byte in data:
        crc ^= byte << 16
        for _ in range(8):
            crc <<= 1
            if crc & 0x1000000:
                crc ^= 0x1864CFB
    return crc & 0xFFFFFF

class RTCM:
    def __init__(self):
        self.buf = bytearray()

    def feed(self, data):
        self.buf.extend(data)
        while self.buf:
            i = self.buf.find(b'\xd3')
            if i < 0:
                self.buf.clear()
                return
            del self.buf[:i]
            if len(self.buf) < 3:
                return
            if self.buf[1] & 0xFC:
                del self.buf[0]
                continue
            n = ((self.buf[1] & 3) << 8) + self.buf[2] + 6
            if len(self.buf) < n:
                return
            packet = bytes(self.buf[:n])
            if crc24q(packet[:-3]) == int.from_bytes(packet[-3:], 'big'):
                del self.buf[:n]
                yield packet
            else:
                del self.buf[0]

class Chunked:
    def __init__(self):
        self.buf = bytearray()
        self.left = None
        self.need_crlf = False

    def feed(self, data):
        self.buf.extend(data)
        while True:
            if self.need_crlf:
                if len(self.buf) < 2:
                    return
                if self.buf[:2] != b'\r\n':
                    raise OSError('Invalid HTTP chunk delimiter')
                del self.buf[:2]
                self.need_crlf = False
            if self.left is None:
                pos = self.buf.find(b'\r\n')
                if pos < 0:
                    if len(self.buf) > 128:
                        raise OSError('Invalid HTTP chunk header')
                    return
                self.left = int(bytes(self.buf[:pos]).split(b';', 1)[0], 16)
                del self.buf[:pos + 2]
                if self.left == 0:
                    raise OSError('Caster ended chunked stream')
                if self.left < 0 or self.left > 16777216:
                    raise OSError('Invalid HTTP chunk size')
            if not self.buf:
                return
            take = min(self.left, len(self.buf))
            out = bytes(self.buf[:take])
            del self.buf[:take]
            self.left -= take
            if not self.left:
                self.left = None
                self.need_crlf = True
            yield out

class Handshake:
    def open_stream(self):
        sock = socket.create_connection((self.connect_host, self.port), timeout=5)
        try:
            if self.tls:
                sock = ssl.create_default_context().wrap_socket(sock, server_hostname=self.host)
            auth = base64.b64encode((self.user + ':' + self.password).encode()).decode('ascii')
            version = '1.1' if self.v2 else '1.0'
            request = ['GET /%s HTTP/%s' % (self.mount, version),
                       'Host: %s:%d' % (self.host, self.caster_port),
                       'User-Agent: NTRIP Lite3/1.0', 'Authorization: Basic ' + auth,
                       'Accept-Encoding: identity', 'Connection: close']
            gga = self.fresh_gga()
            if self.v2:
                request.append('Ntrip-Version: Ntrip/2.0')
                if self.vrs and gga:
                    request.append('Ntrip-GGA: ' + gga.decode('ascii'))
            sock.sendall(('\r\n'.join(request) + '\r\n\r\n').encode('ascii'))
            # Read only the status line first. ICY v1 ends there; HTTP has headers.
            buf = bytearray()
            deadline = time.monotonic() + 10
            sock.settimeout(0.5)
            while b'\r\n' not in buf:
                if not RUNNING or time.monotonic() > deadline:
                    raise OSError('Caster status timeout')
                try:
                    data = sock.recv(4096)
                except socket.timeout:
                    self.read_gga()
                    continue
                if not data:
                    raise OSError('Caster closed before status')
                buf.extend(data)
                if len(buf) > 32768:
                    raise OSError('Oversize caster response')
            line, _, tail = buf.partition(b'\r\n')
            status = bytes(line).split()
            if len(status) < 2 or status[0] not in (b'ICY', b'HTTP/1.0', b'HTTP/1.1') or status[1] != b'200':
                code = status[1].decode('ascii', 'replace') if len(status) > 1 and status[1].isdigit() else 'unknown'
                raise OSError('Caster rejected stream (status %s); check account/mountpoint/protocol' % code)
            chunked = False
            if status[0].startswith(b'HTTP/'):
                header = bytearray(tail)
                while not header.startswith(b'\r\n') and b'\r\n\r\n' not in header:
                    if not RUNNING or time.monotonic() > deadline or len(header) > 32768:
                        raise OSError('Caster header timeout/oversize')
                    try:
                        data = sock.recv(4096)
                    except socket.timeout:
                        self.read_gga()
                        continue
                    if not data:
                        raise OSError('Caster closed during headers')
                    header.extend(data)
                if header.startswith(b'\r\n'):
                    lines, tail = b'', header[2:]
                else:
                    lines, _, tail = header.partition(b'\r\n\r\n')
                headers = {}
                for h in lines.split(b'\r\n'):
                    key, sep, val = h.partition(b':')
                    if sep:
                        headers[bytes(key.strip().lower())] = bytes(val.strip().lower())
                if b'sourcetable' in headers.get(b'content-type', b''):
                    raise OSError('Caster returned sourcetable, not RTCM stream')
                if headers.get(b'content-encoding', b'identity') not in (b'', b'identity'):
                    raise OSError('Unsupported caster content encoding')
                chunked = b'chunked' in headers.get(b'transfer-encoding', b'')
            sock.settimeout(0.2)
            return sock, bytes(tail), chunked
        except BaseException:
            sock.close()
            raise
