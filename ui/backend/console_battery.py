"""Read the audited Lite3 208-byte RobotState; never opens a control socket."""
import math
import struct


def decode_robot_battery(payload):
    # Jetson protocol.hpp: RobotStateReceived uses pack(4), data at offset 12.
    # Its RobotState has native 8-byte doubles and battery_level at offset 176.
    if len(payload)!=220:return None
    code,size,kind=struct.unpack_from('<iii',payload)
    if (code,size,kind)!=(2305,208,1):return None
    percent=struct.unpack_from('<d',payload,188)[0]
    if not math.isfinite(percent) or not 0<=percent<=100:return None
    return percent


def decode_battery_ethernet(packet):
    if len(packet)<42 or packet[12:14]!=b'\x08\x00':return None
    ip=14;ihl=(packet[ip]&15)*4
    if packet[ip]>>4!=4 or ihl<20 or packet[ip+9]!=17:return None
    if struct.unpack_from('!H',packet,ip+6)[0]&0x3fff:return None
    udp=ip+ihl
    if udp+8>len(packet) or packet[ip+12:ip+16]!=bytes([192,168,1,120]):return None
    _,destination,size,_=struct.unpack_from('!HHHH',packet,udp)
    if destination!=43897 or size<8 or udp+size>len(packet):return None
    return decode_robot_battery(packet[udp+8:udp+size])


class BatteryPcapDecoder:
    """Incremental bounded parser: SSH reads need not align with pcap records."""
    def __init__(self):self.buffer=bytearray();self.endian=None;self.records=0

    def feed(self,data):
        if len(self.buffer)+len(data)>1024*1024:raise ValueError('电量数据缓冲超过1MiB，丢弃并重连')
        self.buffer.extend(data);readings=[]
        if self.endian is None:
            if len(self.buffer)<24:return readings
            magic=bytes(self.buffer[:4])
            if magic==b'\xd4\xc3\xb2\xa1':self.endian='<'
            elif magic==b'\xa1\xb2\xc3\xd4':self.endian='>'
            else:raise ValueError('不支持的 pcap 格式')
            if struct.unpack_from(self.endian+'I',self.buffer,20)[0]!=1:raise ValueError('需要 Ethernet 抓包格式')
            del self.buffer[:24]
        offset=0
        while offset+16<=len(self.buffer):
            sec,usec,length,_=struct.unpack_from(self.endian+'IIII',self.buffer,offset)
            if length>65535 or usec>=1000000:raise ValueError('无效 pcap 记录')
            if offset+16+length>len(self.buffer):break
            value=decode_battery_ethernet(self.buffer[offset+16:offset+16+length])
            offset+=16+length;self.records+=1
            if value is not None:readings.append({'packet_unix':sec+usec/1e6,'battery_percent':value})
        del self.buffer[:offset]
        return readings


def read_battery_pcap(data):
    parser=BatteryPcapDecoder();readings=parser.feed(data)
    if parser.endian is None:raise ValueError('未捕获到有效状态包；检查 sudo 权限及底盘是否开机')
    if parser.buffer:raise ValueError('pcap 数据不完整')
    return readings
