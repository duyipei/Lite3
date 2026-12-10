"""Offline protocol, transport, persistence and dashboard acceptance tests."""
import datetime as dt
import json
import math
import os
import tempfile
import unittest
from unittest.mock import patch
from pathlib import Path
from gnss import GNSS, checked_line, coordinate, crc32_unicore, line_from_fields
from storage import JSONLog, atomic_json
from transport_legacy import RTCM, Chunked, crc24q
from rtk_status import load_snapshot


def nmea(body):
    return line_from_fields(body.split(','))


def diagnostic(body):
    line=nmea(body)
    return line[:-2]+b'%02X'%(int(line[-2:],16)^ord('$'))


def universal(kind,payload,tow=216018000):
    body=('%s,90,GPS,FINE,2448,%d,0,0,18,10;'%(kind,tow)+payload).encode()
    return b'#'+body+b'*%08x'%crc32_unicore(body)


def gga(tod='120000.00',quality=4,lat='3112.123456789',ns='N',lon='12130.987654321',ew='E'):
    return nmea('GNGGA,%s,%s,%s,%s,%s,%d,16,0.8,23.4567,M,-8.1234,M,1.0,0012'%(tod,lat,ns,lon,ew,quality))


def rtcm_packet(payload=b'\x43\x20\x01\x02\x03'):
    header=b'\xd3'+bytes([(len(payload)>>8)&3,len(payload)&255])
    packet=header+payload
    return packet+crc24q(packet).to_bytes(3,'big')


class ProtocolTests(unittest.TestCase):
    def setUp(self):
        self.g=GNSS()

    def feed(self,line,t=100):
        return self.g.ingest(line,t,1796731200+t-100)

    def test_known_nmea_checksum_and_coordinate(self):
        self.assertTrue(self.feed(b'$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47'))
        x=self.g.snapshot(100,1796731200)
        self.assertAlmostEqual(x['latitude_deg'],48.1173)
        self.assertAlmostEqual(x['longitude_deg'],11.5166666666667)
        self.assertAlmostEqual(x['ellipsoid_height_m'],592.3)

    def test_real_um982_administrative_reply_checksum(self):
        self.assertEqual(checked_line(b'$command,CONFIG,response: OK*54')[1],'command,CONFIG,response: OK')
        self.assertEqual(checked_line(b'$CONFIG,COM1,CONFIG COM1 115200*23')[1],'CONFIG,COM1,CONFIG COM1 115200')
        with self.assertRaises(ValueError):
            checked_line(nmea('CONFIG,COM1,CONFIG COM1 115200'))
        self.assertTrue(self.feed(b'$GNGGA,,,,,,0,,,,,,,,*78'))

    def test_southern_western_sign_and_raw_precision(self):
        self.feed(gga(ns='S',ew='W'))
        x=self.g.snapshot(100,1796731200)
        self.assertLess(x['latitude_deg'],0)
        self.assertLess(x['longitude_deg'],0)
        self.assertEqual(x['raw_gga']['raw_latitude_nmea'],'3112.123456789')
        self.assertEqual(x['latitude_decimal'],'-31.20205761315')

    def test_degree_boundaries(self):
        self.assertEqual(coordinate('9000.0','S',True)[0],-90)
        self.assertEqual(coordinate('18000.0','W',False)[0],-180)
        for value,hem,lat in [('9160.0','N',True),('1260.0','N',True),('12130.0','S',False),('NaN','N',True)]:
            with self.assertRaises(ValueError):
                coordinate(value,hem,lat)

    def test_heights_not_interchanged(self):
        self.feed(gga())
        x=self.g.snapshot(100,1796731200)
        self.assertAlmostEqual(x['altitude_msl_m'],23.4567)
        self.assertAlmostEqual(x['geoid_separation_m'],-8.1234)
        self.assertAlmostEqual(x['ellipsoid_height_m'],15.3333)

    def test_no_geoid_no_ellipsoid_height(self):
        self.feed(nmea('GNGGA,120000,3112.1,N,12130.9,E,1,8,1,25,M,,M,,'))
        self.assertIsNone(self.g.snapshot(100,0)['ellipsoid_height_m'])

    def test_checksum_and_nonfinite_rejected(self):
        self.assertFalse(self.feed(gga()[:-2]+b'00'))
        self.assertFalse(self.feed(nmea('GNGGA,120000,3112.1,N,12130.9,E,4,16,nan,25,M,2,M,1,')))
        self.assertFalse(self.g.snapshot(100,0)['position_valid'])

    def test_quality_mapping(self):
        for quality,name in [(0,'NO_FIX'),(1,'SINGLE'),(2,'DGPS'),(4,'RTK_FIXED'),(5,'RTK_FLOAT')]:
            g=GNSS();g.ingest(gga(quality=quality),100,0)
            x=g.snapshot(100,0)
            self.assertEqual(x['fix_type'],name)
            self.assertEqual(x['position_valid'],quality!=0)

    def test_no_fix_empty_fields(self):
        self.assertTrue(self.feed(b'$GNGGA,,,,,,0,,,,,,,,*78'))
        x=self.g.snapshot(100,0)
        self.assertFalse(x['position_valid'])
        self.assertIsNone(x['latitude_deg'])
        self.assertIsNone(self.g.fresh_gga(100))

    def test_stale_and_device_loss(self):
        self.feed(gga())
        self.assertFalse(self.g.snapshot(105,0)['position_valid'])
        self.assertIsNone(self.g.fresh_gga(105))
        self.assertFalse(self.g.snapshot(100,0,False)['position_valid'])
        self.g.invalidate()
        self.assertIsNone(self.g.snapshot(100,0)['latitude_deg'])

    def test_repeated_old_measurement_not_fresh(self):
        self.feed(gga())
        self.feed(gga(),105)
        self.assertFalse(self.g.snapshot(105,0)['position_valid'])

    def test_out_of_order_and_midnight(self):
        self.feed(gga('235959'))
        self.feed(gga('000000'),101)
        self.assertTrue(self.g.snapshot(101,0)['position_valid'])
        self.feed(gga('235958'),102)
        self.assertEqual(self.g.data['gga']['gnss_utc_tod'],'000000')

    def test_gst_standards_and_covariance(self):
        self.feed(gga())
        self.feed(nmea('GNGST,120000,0.1,0.02,0.01,30,0.01,0.02,0.03'))
        x=self.g.snapshot(100,0)
        self.assertEqual(x['sigma_lat_m'],0.01)
        self.assertAlmostEqual(x['horizontal_std_rss_m'],math.sqrt(0.0005))
        self.assertEqual(x['position_covariance_enu_m2'],[0.0004,0,0,0,0.0001,0,0,0,0.0009])
        self.assertEqual(x['hdop'],0.8)

    def test_gst_different_epoch_not_used(self):
        self.feed(gga())
        self.feed(nmea('GNGST,115950,0.1,0.02,0.01,30,0.01,0.02,0.03'))
        self.assertIsNone(self.g.snapshot(100,0)['sigma_lat_m'])

    def test_ths_valid_invalid_and_not_body_heading(self):
        self.feed(nmea('GNTHS,90.0000,A'))
        x=self.g.snapshot(100,0)
        self.assertTrue(x['heading_valid'])
        self.assertAlmostEqual(x['baseline_yaw_enu_rad'],0)
        self.assertIsNone(x['body_yaw_enu_rad'])
        self.feed(nmea('GNTHS,0.0000,V'),101)
        self.assertFalse(self.g.snapshot(101,0)['heading_valid'])
        self.assertIsNone(self.g.snapshot(101,0)['heading_deg'])

    def test_rmc_course_cannot_become_heading(self):
        self.feed(nmea('GNRMC,120000,A,3112.1,N,12130.9,E,0,123.4,081226,,,A'))
        x=self.g.snapshot(100,0)
        self.assertEqual(x['course_over_ground_deg'],123.4)
        self.assertFalse(x['heading_valid'])

    def test_no_date_inferred_from_system(self):
        self.feed(gga())
        self.assertIsNone(self.g.snapshot(100,1796731200)['gnss_time'])
        self.feed(nmea('GNRMC,120000,A,3112.1,N,12130.9,E,0,0,081226,,,A'))
        self.assertEqual(self.g.snapshot(100,1796731200)['gnss_time'],'2026-12-08T12:00:00.000Z')

    def test_known_unicore_crc_vector(self):
        body=b'BESTNAVA,98,GPS,UNKNOWN,1,673000,25164,0,18,1;INSUFFICIENT_OBS,NONE,0.00000000000,0.00000000000,-17.0000,17.0000,ERROR,0.0000,0.0000,0.0000,"",0.000,0.000,0,0,0,0,0,00,00,00,INSUFFICIENT_OBS,NONE,0.000,0.000,0.0000,0.000000,0.0000,0.0000,0.0000'
        self.assertEqual(crc32_unicore(body),0x3ed07622)
        self.assertTrue(self.feed(b'#'+body+b'*3ed07622'))
        self.assertFalse(self.g.snapshot(100,0)['position_valid'])

    def test_uniheading_status_baseline_pitch_and_crc(self):
        self.feed(universal('UNIHEADINGA','SOL_COMPUTED,NARROW_INT,1.234,270.0,2.5,0,0.1,0.2,"",20,16,16,16,0,00,0,0'))
        x=self.g.snapshot(100,0)
        self.assertTrue(x['heading_valid'])
        self.assertEqual(x['heading_std_deg'],0.1)
        self.assertEqual(x['pitch_deg'],2.5)
        self.assertEqual(x['baseline_length_m'],1.234)
        self.assertFalse(self.g.snapshot(105,0)['heading_valid'])
        bad=universal('UNIHEADINGA','INSUFFICIENT_OBS,NONE,0,0,0,0,0,0,"",0,0,0,0,0,00,0,0',216019000)
        self.feed(bad,101)
        self.assertFalse(self.g.snapshot(101,0)['heading_valid'])
        self.assertIsNone(self.g.snapshot(101,0)['heading_deg'])
        self.assertFalse(self.feed(bad[:-8]+b'00000000'))

    def test_ins_heading_not_dual_antenna(self):
        self.feed(universal('UNIHEADINGA','SOL_COMPUTED,INS,1,90,0,0,0.1,0.1,"",20,16,16,16,0,00,0,0'))
        self.assertFalse(self.g.snapshot(100,0)['heading_valid'])

    def test_configured_body_offset(self):
        self.g=GNSS(heading_offset_deg=10)
        self.feed(nmea('GNTHS,90,A'))
        self.assertAlmostEqual(self.g.snapshot(100,0)['body_yaw_enu_rad'],math.radians(10))

    def test_bestnav_fields_and_height(self):
        self.feed(universal('BESTNAVA','SOL_COMPUTED,NARROW_INT,31.12345678901,121.98765432109,25.1234,-8.3456,WGS84,0.01,0.02,0.03,"0",1,0,30,18,18,0,0,00,00,00'))
        x=self.g.snapshot(100,0)
        self.assertTrue(x['position_valid'])
        self.assertEqual(x['fix_type'],'RTK_FIXED')
        self.assertEqual(x['latitude_decimal'],'31.12345678901')
        self.assertAlmostEqual(x['ellipsoid_height_m'],16.7778)
        self.assertEqual(x['satellites_tracked'],30)
        self.assertTrue(x['gnss_time_valid'])

    def test_no_fix_gga_overrides_old_best(self):
        self.feed(universal('BESTNAVA','SOL_COMPUTED,NARROW_INT,31.1,121.9,25,-8,WGS84,0.01,0.02,0.03,"0",1,0,30,18,18,0,0,00,00,00'))
        self.feed(gga(quality=0))
        self.assertFalse(self.g.snapshot(100,0)['position_valid'])

    def test_gsa_dop_not_position_error(self):
        self.feed(nmea(','.join(['GNGSA','A','3']+['01','02']+['']*10+['1.5','0.8','1.2','1'])))
        x=self.g.snapshot(100,0)
        self.assertEqual(x['pdop'],1.5)
        self.assertEqual(x['vdop'],1.2)
        self.assertIsNone(x['sigma_lat_m'])

    def test_gsv_complete_group_and_expiration(self):
        self.feed(nmea('GPGSV,2,1,05,01,45,180,42,02,30,90,35,03,20,20,,04,10,300,25,1'))
        self.assertFalse(self.g.snapshot(100,0)['satellites_by_signal'])
        self.feed(nmea('GPGSV,2,2,05,05,20,45,38,1'),100.1)
        x=self.g.snapshot(100.1,0)
        self.assertEqual(len(x['satellites_by_signal']['GP:1']['signals']),5)
        self.assertIsNone(x['satellites_by_signal']['GP:1']['signals'][2]['cn0_dbhz'])
        self.assertFalse(self.g.snapshot(120,0)['satellites_by_signal'])


class TransportTests(unittest.TestCase):
    def test_crc24q_known_standard_vector(self):
        self.assertEqual(crc24q(b'123456789'),0xCDE703)

    def test_fragmented_and_corrupt_rtcm_resync(self):
        p=rtcm_packet()
        r=RTCM()
        self.assertEqual(list(r.feed(b'noise'+p[:4])),[])
        self.assertEqual(list(r.feed(p[4:])),[p])
        self.assertEqual(list(r.feed(p[:-1]+b'\x00'+p)),[p])

    def test_bad_reserved_bits(self):
        p=rtcm_packet()
        self.assertEqual(list(RTCM().feed(b'\xd3\xfc\x00'+p)),[p])

    def test_chunked_split_and_extension(self):
        d=Chunked()
        out=[]
        for part in [b'4;foo=x\r',b'\nWi',b'ki\r\n5\r\nped',b'ia\r\n']:
            out.extend(d.feed(part))
        self.assertEqual(b''.join(out),b'Wikipedia')
        with self.assertRaises(OSError):
            list(d.feed(b'0\r\n\r\n'))

    def test_unbounded_chunk_header_rejected(self):
        with self.assertRaises(OSError):
            list(Chunked().feed(b'x'*129))


class PersistenceTests(unittest.TestCase):
    def test_rotation_bounded_and_private(self):
        with tempfile.TemporaryDirectory() as tmp:
            path=str(Path(tmp)/'positions.jsonl')
            log=JSONLog(path,160,2,minimum_free=0)
            for i in range(40):
                log.append(dict(i=i,value='x'*40))
            log.close()
            files=list(Path(tmp).glob('positions.jsonl*'))
            self.assertEqual(len(files),3)
            self.assertLessEqual(sum(p.stat().st_size for p in files),480)
            self.assertTrue(all(p.stat().st_mode&0o077==0 for p in files))
            self.assertIn('39',Path(path).read_text())

    def test_atomic_json_and_restart_readable(self):
        with tempfile.TemporaryDirectory() as tmp:
            path=str(Path(tmp)/'latest.json')
            for i in range(10):
                atomic_json(path,dict(i=i))
            self.assertEqual(json.loads(Path(path).read_text()),dict(i=9))
            self.assertEqual(os.stat(path).st_mode&0o777,0o600)
            self.assertFalse(Path(path+'.tmp').exists())

    def test_dashboard_rejects_stale_previous_boot(self):
        with tempfile.TemporaryDirectory() as tmp:
            path=str(Path(tmp)/'latest.json')
            atomic_json(path,dict(boot_id='old',position_valid=True,heading_valid=True,latitude_deg=31.2,heading_deg=42,fix_type='RTK_FIXED'))
            value=load_snapshot(path)
            self.assertFalse(value['position_valid'])
            self.assertIsNone(value['heading_deg'])
            self.assertEqual(value['ntrip_state'],'STALE_SNAPSHOT')


class ReceiverConfigurationTests(unittest.TestCase):
    def setUp(self):
        from lite3_rtk_client import Client
        self.tmp=tempfile.TemporaryDirectory()
        self.base=Path(self.tmp.name)
        self.env=patch.dict(os.environ,dict(NTRIP_HOST='offline.invalid',NTRIP_USER='unit_user',
            NTRIP_PASSWORD='unit_password',NTRIP_MOUNTPOINT='offline',
            RTK_RUNTIME_DIR=str(self.base/'run'),RTK_LOG_DIR=str(self.base/'log'),
            RTK_STATE_DIR=str(self.base/'state'),RTK_MIN_FREE_MB='0'))
        self.env.start()
        with patch.object(Client,'read_clock_status',return_value={}):
            self.client=Client()

    def tearDown(self):
        for log in self.client.logs.values():
            log.close()
        self.client.owner.close()
        self.env.stop()
        self.tmp.cleanup()

    def capture_original(self):
        self.client.parser.firmware=dict(model='UM982',firmware='R4.10Build25164')
        self.client.protocol_line(diagnostic('CONFIG,COM1,CONFIG COM1 115200'),100)
        self.client.protocol_line(b'#UNILOGLIST,66,GPS,FINE,2448,216000000,0,0,18,33;',100)
        self.client.protocol_line(b'< 1',100)
        self.client.protocol_line(b'< GPGGA COM1 1',100)
        self.client.record_original(100)

    def test_no_configuration_changes_without_recorded_baseline(self):
        self.assertFalse(self.client.enable_messages())
        self.assertFalse(self.client.commands)
        self.assertFalse(self.client.profile_path.exists())

    def test_adds_only_missing_verified_messages_and_can_restore(self):
        self.capture_original()
        self.assertTrue((self.base/'state'/'receiver-original.json').exists())
        for kind in ('GNGGA','GPGST','GPGSA','GPGSV'):
            self.client.parser.seen[kind]=100
        self.client.parser.seen.update(BESTNAVA=100,UNIHEADINGA=100)
        for command in ('BESTNAVA','UNIHEADINGA'):
            self.client.protocol_line(diagnostic('command,'+command+',response: OK'),100)
        self.assertTrue(self.client.enable_messages())
        self.assertEqual(self.client.commands,['BESTNAVA 1','UNIHEADINGA 1'])
        request=self.base/'run'/'requests'/'test.json'
        atomic_json(str(request),dict(action='restore'))
        self.client.ser=object()  # control queue requires availability; it never touches this object
        self.client.process_control(101)
        self.assertEqual(self.client.commands,['UNLOG BESTNAVA','UNLOG UNIHEADINGA'])
        self.assertFalse(self.client.profile['enabled'])
        self.assertFalse(any('SAVECONFIG' in x or 'FRESET' in x for x in self.client.commands))

    def test_version_omits_receiver_licensing_and_serial(self):
        raw=universal('VERSIONA','"UM982","R4.10Build25164","part","PRIVATE_SERIAL","PRIVATE_AUTHORIZATION","2026/05/21"')
        self.client.parser.ingest(raw,100,0)
        self.client.protocol_line(raw,100)
        text=(self.base/'log'/'protocol.jsonl').read_text()
        self.assertIn('R4.10Build25164',text)
        self.assertNotIn('PRIVATE_SERIAL',text)
        self.assertNotIn('PRIVATE_AUTHORIZATION',text)

    def test_unsupported_firmware_refuses_message_configuration(self):
        self.capture_original()
        self.client.parser.firmware['model']='unverified'
        self.assertFalse(self.client.enable_messages())
        self.assertFalse(self.client.commands)


if __name__=='__main__':
    unittest.main(verbosity=2)
