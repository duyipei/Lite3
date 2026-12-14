"""Stream framing and freshness regressions; no robot or sudo is used."""
import os,struct,unittest
from unittest.mock import Mock,patch
os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
from PyQt5.QtWidgets import QApplication
from ui.backend.console_battery import BatteryPcapDecoder,read_battery_pcap
from ui.battery import BatteryLink


def capture(percent=53.,stamp=200.):
    payload=bytearray(220);struct.pack_into('<iii',payload,0,2305,208,1);struct.pack_into('<d',payload,188,percent)
    ip=bytearray(20);ip[0]=0x45;ip[9]=17;ip[12:16]=bytes([192,168,1,120])
    ethernet=b'\0'*12+b'\x08\x00'+ip+struct.pack('!HHHH',43893,43897,228,0)+payload
    header=struct.pack('<IHHIIII',0xa1b2c3d4,2,4,0,0,512,1)
    sec=int(stamp);micros=round((stamp-sec)*1e6)
    return header+struct.pack('<IIII',sec,micros,len(ethernet),len(ethernet))+ethernet


class StreamingBatteryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.app=QApplication.instance() or QApplication([])

    def test_ssh_can_split_every_byte_and_coalesce_records(self):
        data=capture(53)+capture(0,201)[24:];decoder=BatteryPcapDecoder();out=[]
        for byte in data:out.extend(decoder.feed(bytes([byte])))
        self.assertEqual([r['battery_percent'] for r in out],[53,0]);self.assertFalse(decoder.buffer)
        self.assertEqual(out,read_battery_pcap(data))

    def test_corrupt_lengths_and_unbounded_buffers_are_rejected(self):
        data=bytearray(capture());struct.pack_into('<I',data,32,100000)
        with self.assertRaises(ValueError):BatteryPcapDecoder().feed(data)
        with self.assertRaises(ValueError):BatteryPcapDecoder().feed(b'x'*(1024*1024+1))

    def link(self,packet_stamp=200.,percent=53.):
        now=[100.2];link=BatteryLink(clock=lambda:now[0]);link.active=True;link.started=100.
        link.parser=BatteryPcapDecoder();link.remote_epoch=None;link.header=bytearray();link.last_packet=-1.
        process=Mock();process.readAllStandardOutput.return_value=b'L3BAT1 200.0\n'+capture(percent,packet_stamp)
        link.process=process;link._read(process)
        return link,process,now

    def test_remote_and_vm_clock_offsets_do_not_change_soc(self):
        link,process,now=self.link(percent=0.)
        self.assertEqual(link.snapshot()['battery_percent'],0.)
        now[0]+=3.;self.assertIsNone(link.snapshot()['battery_percent'])
        link.process=None;link.stop()

    def test_replayed_timestamp_does_not_refresh_age(self):
        link,process,now=self.link();received=link.value['received_monotonic'];now[0]+=1
        process.readAllStandardOutput.return_value=capture()[24:];link._read(process)
        self.assertEqual(link.value['received_monotonic'],received)
        link.process=None;link.stop()

    def test_stale_battery_is_labelled_as_history_not_a_live_value(self):
        link,process,now=self.link();now[0]+=4
        sample=link.snapshot()
        self.assertIsNone(sample['battery_percent']);self.assertFalse(sample['fresh'])
        self.assertEqual(sample['last_battery_percent'],53.)
        now[0]+=30;self.assertNotIn('last_battery_percent',link.snapshot())
        link.process=None;link.stop()

    def test_verified_clock_does_not_charge_ssh_setup_time_to_fresh_packets(self):
        import time
        link,process,now=self.link();now[0]=106.
        link.clock_sync=lambda:dict(valid=True,offset_ns=100_000_000_000,
            uncertainty_ms=5.,calibrated_monotonic_ns=time.monotonic_ns())
        process.readAllStandardOutput.return_value=capture(52.,201.)[24:]
        with patch('ui.battery.time.time_ns',return_value=101_200_000_000):link._read(process)
        self.assertEqual(link.snapshot()['battery_percent'],52.)
        self.assertAlmostEqual(link.value['age_seconds'],.2)
        link.process=None;link.stop()

    def test_old_buffered_packets_are_not_marked_fresh(self):
        link,process,now=self.link(packet_stamp=195.)
        self.assertIsNone(link.snapshot()['battery_percent']);link.process=None;link.stop()

    def test_old_process_cannot_update_a_reconnected_session(self):
        link,process,now=self.link();value=link.value.copy()
        old=Mock();old.readAllStandardOutput.return_value=capture(99)
        link._read(old);self.assertEqual(link.value,value)
        link.process=None;link.stop()


if __name__=='__main__':unittest.main()
