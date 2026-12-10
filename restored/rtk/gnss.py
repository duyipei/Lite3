"""UM982 ASCII/NMEA decoding. Standard library only, Python 3.8.

No serial, network, ROS or motion interfaces. Unknown values remain None.
Unicore N4 reference: BESTNAV (MSL height), UNIHEADING (ANT1 -> ANT2).
"""
import csv
import datetime as dt
import math
import re
import time
from collections import Counter, deque
from decimal import Decimal, localcontext

UTC = dt.timezone.utc
FIX = {0: 'NO_FIX', 1: 'SINGLE', 2: 'DGPS', 3: 'PPS', 4: 'RTK_FIXED',
       5: 'RTK_FLOAT', 6: 'DEAD_RECKONING', 7: 'MANUAL', 8: 'SIMULATED'}
VALID_QUALITY = (1, 2, 4, 5)
HEADING_TYPES = {'NARROW_INT', 'WIDE_INT', 'L1_INT', 'NARROW_FLOAT', 'L1_FLOAT'}


def utcstamp(wall=None):
    return dt.datetime.fromtimestamp(time.time() if wall is None else wall, UTC).isoformat(timespec='milliseconds').replace('+00:00', 'Z')


def number(value, minimum=None, maximum=None):
    if value == '' or value is None:
        return None
    out = float(value)
    if not math.isfinite(out) or (minimum is not None and out < minimum) or (maximum is not None and out > maximum):
        raise ValueError('out of range')
    return out


def coordinate(value, direction, latitude):
    """Return float AND unrounded decimal string; retain NMEA text separately."""
    if not value or not direction:
        return None, None
    if not re.fullmatch(r'\d{%d}\.\d+|\d{%d}' % ((4, 4) if latitude else (5, 5)), value):
        raise ValueError('coordinate syntax')
    if direction not in (('N', 'S') if latitude else ('E', 'W')):
        raise ValueError('hemisphere')
    with localcontext() as ctx:
        ctx.prec = 32
        raw = Decimal(value)
        degree = int(raw // 100)
        minute = raw - degree * 100
        limit = 90 if latitude else 180
        if minute >= 60 or degree > limit or (degree == limit and minute != 0):
            raise ValueError('coordinate range')
        out = Decimal(degree) + minute / 60
        if direction in ('S', 'W'):
            out = -out
        return float(out), format(out, 'f')


def time_of_day(text):
    if not re.fullmatch(r'\d{6}(\.\d+)?', text or ''):
        return None
    h, m, s = int(text[:2]), int(text[2:4]), float(text[4:])
    if h > 23 or m > 59 or not 0 <= s < 61:
        raise ValueError('UTC time')
    return h * 3600 + m * 60 + s


def tod_difference(a, b):
    return (a - b + 43200) % 86400 - 43200


def crc32_unicore(data):
    # Reflected polynomial, initial 0, no final XOR. Excludes '#' and '*'.
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0xEDB88320 if crc & 1 else 0)
    return crc


def checked_line(line):
    """Return (prefix, body), rejecting every malformed checksum."""
    raw = line.encode('ascii') if isinstance(line, str) else bytes(line)
    raw = raw.strip(b'\r\n')
    if len(raw) > 16384 or raw[:1] not in (b'$', b'#') or b'*' not in raw:
        raise ValueError('frame')
    body, check = raw[1:].rsplit(b'*', 1)
    expected = 0
    if raw[:1] == b'$':
        if not re.fullmatch(b'[0-9a-fA-F]{2}', check):
            raise ValueError('NMEA checksum syntax')
        for byte in body:
            expected ^= byte
        # UM982 R4.10 administrative replies include the '$' in their XOR.
        # This is a separate diagnostic protocol, never a fallback for NMEA fixes.
        if body.startswith((b'command,',b'CONFIG,',b'MODE,',b'MASK,')):
            expected ^= ord('$')
    else:
        if not re.fullmatch(b'[0-9a-fA-F]{8}', check):
            raise ValueError('Unicore checksum syntax')
        expected = crc32_unicore(body)
    if expected != int(check, 16):
        raise ValueError('checksum mismatch')
    return chr(raw[0]), body.decode('ascii')


def wrap_radians(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


class GNSS:
    def __init__(self, stale_s=4.0, heading_offset_deg=None):
        self.stale_s = stale_s
        self.heading_offset_deg = heading_offset_deg
        self.data = {}
        self.seen = {}
        self.counts = Counter()
        self.rejected = Counter()
        self.arrivals = {}
        self.epochs = {}
        self.gsa = {}
        self.gsv = {}
        self.gsv_parts = {}
        self.firmware = None

    def _put(self, name, value, mono, wall, epoch=None, cyclic=False):
        progress = mono
        if epoch is not None and name in self.epochs:
            previous, changed = self.epochs[name]
            delta = tod_difference(epoch, previous) if cyclic else epoch - previous
            if delta < -0.001:
                self.rejected['out_of_order_' + name] += 1
                return False
            if abs(delta) < 0.001:
                progress = changed
        if epoch is not None:
            self.epochs[name] = (epoch, progress)
        value.update(rx_mono=mono, rx_wall=wall, progress_mono=progress)
        self.data[name] = value
        return True

    def fresh(self, name, now):
        obj = self.data.get(name)
        return bool(obj and 0 <= now - obj['rx_mono'] <= self.stale_s and 0 <= now - obj['progress_mono'] <= self.stale_s)

    def ingest(self, line, mono=None, wall=None):
        mono = time.monotonic() if mono is None else mono
        wall = time.time() if wall is None else wall
        try:
            prefix, body = checked_line(line)
            kind = body.split(',', 1)[0].split(';', 1)[0]
            self.seen[kind] = mono
            self.counts[kind] += 1
            self.arrivals.setdefault(kind, deque(maxlen=32)).append(mono)
            if prefix == '#':
                self._universal(body, mono, wall)
            else:
                fields = body.split(',')
                if re.fullmatch('[A-Z]{2}(GGA|GST|RMC|ZDA|THS|VTG|GSA|GSV)', kind):
                    getattr(self, '_' + kind[-3:].lower())(fields, mono, wall)
            return True
        except (ValueError, IndexError, UnicodeError, ArithmeticError, csv.Error):
            self.rejected['bad_sentence'] += 1
            return False

    def _gga(self, f, mono, wall):
        if len(f) < 15:
            raise ValueError('short GGA')
        q = int(f[6] or '0')
        sat = int(f[7]) if f[7] else None
        if q not in FIX or (sat is not None and not 0 <= sat <= 255):
            raise ValueError('GGA enum')
        lat, lattext = coordinate(f[2], f[3], True)
        lon, lontext = coordinate(f[4], f[5], False)
        h = number(f[9]) if f[10] == 'M' else None
        n = number(f[11]) if f[12] == 'M' else None
        tod = time_of_day(f[1])
        obj = dict(gga_quality=q, fix_type=FIX[q], latitude_deg=lat, longitude_deg=lon,
                   latitude_decimal=lattext, longitude_decimal=lontext,
                   altitude_msl_m=h, geoid_separation_m=n,
                   ellipsoid_height_m=None if h is None or n is None else h+n,
                   satellites_used=sat, hdop=number(f[8], 0), diff_age_s=number(f[13], 0),
                   gnss_utc_tod=f[1] or None, tod=tod,
                   position_reported_valid=q in VALID_QUALITY and lat is not None and lon is not None and tod is not None,
                   raw_latitude_nmea=f[2], raw_latitude_hemisphere=f[3],
                   raw_longitude_nmea=f[4], raw_longitude_hemisphere=f[5], raw_height_msl=f[9], raw_geoid=f[11],
                   sentence=line_from_fields(f))
        self._put('gga', obj, mono, wall, tod, True)

    def _gst(self, f, mono, wall):
        if len(f) < 9:
            raise ValueError('short GST')
        obj = dict(tod=time_of_day(f[1]), sigma_lat_m=number(f[6], 0),
                   sigma_lon_m=number(f[7], 0), sigma_alt_m=number(f[8], 0),
                   ellipse_major_std_m=number(f[3], 0), ellipse_minor_std_m=number(f[4], 0),
                   ellipse_orientation_deg=number(f[5], 0, 360))
        self._put('gst', obj, mono, wall, obj['tod'], True)

    def _rmc(self, f, mono, wall):
        if len(f) < 10:
            raise ValueError('short RMC')
        tod = time_of_day(f[1])
        date = None
        if f[2] == 'A' and re.fullmatch(r'\d{6}', f[9]) and tod is not None and (len(f) < 13 or f[12] not in ('N', 'S', 'M')):
            yy = int(f[9][4:6])
            date = dt.date(2000+yy if yy < 80 else 1900+yy, int(f[9][2:4]), int(f[9][:2]))
        obj = dict(date=date, tod=tod, valid=date is not None,
                   course_over_ground_deg=number(f[8], 0, 360) if f[2] == 'A' else None)
        self._put('rmc', obj, mono, wall, tod, True)

    def _zda(self, f, mono, wall):
        tod = time_of_day(f[1])
        date = dt.date(int(f[4]), int(f[3]), int(f[2])) if all(f[2:5]) else None
        self._put('zda', dict(tod=tod, date=date, valid=date is not None and tod is not None), mono, wall, tod, True)

    def _ths(self, f, mono, wall):
        heading = number(f[1], 0, 360)
        self._put('ths', dict(heading_raw_deg=heading, heading_solution_status=f[2],
                             heading_solution_type=None, heading_reported_valid=f[2] == 'A' and heading is not None,
                             heading_std_deg=None, baseline_length_m=None, pitch_raw_deg=None,
                             pitch_std_deg=None), mono, wall)

    def _vtg(self, f, mono, wall):
        valid = len(f) > 9 and f[9] in ('A', 'D', 'P', 'R', 'F')
        self._put('vtg', dict(course_over_ground_deg=number(f[1], 0, 360) if valid else None), mono, wall)

    def _gsa(self, f, mono, wall):
        if len(f) < 18:
            raise ValueError('short GSA')
        system = f[18] if len(f) > 18 else None
        key = f[0][:2] + ':' + (system or 'unspecified')
        self.gsa[key] = dict(talker=f[0][:2], system_id=system, mode=f[2],
                             satellites_used_ids=[x for x in f[3:15] if x], pdop=number(f[15], 0),
                             hdop=number(f[16], 0), vdop=number(f[17], 0), rx_mono=mono)

    def _gsv(self, f, mono, wall):
        total, part, visible = int(f[1]), int(f[2]), int(f[3] or '0')
        if not 1 <= part <= total <= 64 or visible > 255:
            raise ValueError('GSV sequence')
        tail = f[4:]
        signal = tail.pop() if len(tail) % 4 == 1 else None
        if len(tail) % 4:
            raise ValueError('GSV fields')
        key = f[0][:2] + ':' + (signal or 'unspecified')
        if part == 1:
            self.gsv_parts[key] = dict(total=total, parts={}, since=mono)
        group = self.gsv_parts.get(key)
        if not group or group['total'] != total or mono - group['since'] > 3:
            return
        satellites = []
        const = {'GP':'GPS/SBAS', 'GB':'BeiDou', 'BD':'BeiDou', 'GL':'GLONASS',
                 'GA':'Galileo', 'GQ':'QZSS', 'GI':'NavIC', 'GN':'mixed/unknown'}.get(f[0][:2], 'unknown')
        for i in range(0, len(tail), 4):
            if tail[i]:
                satellites.append(dict(satellite_id=tail[i], talker=f[0][:2], constellation=const,
                                       signal_id=signal, elevation_deg=number(tail[i+1], -90, 90),
                                       azimuth_deg=number(tail[i+2], 0, 360), cn0_dbhz=number(tail[i+3], 0)))
        group['parts'][part] = satellites
        if len(group['parts']) == total:
            self.gsv[key] = dict(rx_mono=mono, visible_count=visible,
                                 signals=[s for j in range(1, total+1) for s in group['parts'][j]])

    def _universal(self, body, mono, wall):
        header, sep, payload = body.partition(';')
        if not sep:
            return
        h = header.split(',')
        f = next(csv.reader([payload]))
        kind = h[0]
        timestamp = None
        epoch = None
        if len(h) >= 10 and h[2] == 'GPS' and h[3] == 'FINE':
            week, ms, leap = int(h[4]), int(h[5]), int(h[8])
            if not 1000 <= week <= 5000 or not 0 <= ms < 604800000 or not 0 <= leap <= 60:
                raise ValueError('GNSS header time')
            epoch = week*604800 + ms/1000.0
            timestamp = (dt.datetime(1980, 1, 6, tzinfo=UTC) + dt.timedelta(seconds=epoch-leap)).isoformat(timespec='milliseconds').replace('+00:00','Z')
        if kind == 'VERSIONA':
            self.firmware = dict(model=f[0], firmware=f[1])  # omit SN/licensing/authorization
        elif kind in ('BESTNAVA', 'BESTPOSA'):
            if len(f) < 17:
                raise ValueError('short position log')
            lat, lon = number(f[2], -90, 90), number(f[3], -180, 180)
            height, geoid = number(f[4]), number(f[5])
            obj = dict(solution_status=f[0], solution_type=f[1], latitude_deg=lat, longitude_deg=lon,
                       latitude_decimal=f[2], longitude_decimal=f[3], altitude_msl_m=height,
                       geoid_separation_m=geoid, ellipsoid_height_m=None if height is None or geoid is None else height+geoid,
                       datum=f[6], sigma_lat_m=number(f[7], 0), sigma_lon_m=number(f[8], 0),
                       sigma_alt_m=number(f[9], 0), diff_age_s=number(f[11], 0), solution_age_s=number(f[12], 0),
                       satellites_tracked=int(f[13]), satellites_used=int(f[14]), gnss_time=timestamp,
                       epoch=epoch, source=kind, position_reported_valid=f[0] == 'SOL_COMPUTED' and
                       f[1] in ('SINGLE','PSRDIFF','WAAS','L1_FLOAT','IONOFREE_FLOAT','NARROW_FLOAT','L1_INT','WIDE_INT','NARROW_INT')
                       and f[6] == 'WGS84' and lat is not None and lon is not None and timestamp is not None)
            self._put('bestpos', obj, mono, wall, epoch)
        elif kind == 'UNIHEADINGA':
            if len(f) < 12:
                raise ValueError('short heading log')
            heading, pitch, baseline = number(f[3], 0, 360), number(f[4], -90, 90), number(f[2], 0)
            obj = dict(heading_raw_deg=heading, pitch_raw_deg=pitch, baseline_length_m=baseline,
                       heading_std_deg=number(f[6], 0), pitch_std_deg=number(f[7], 0),
                       heading_solution_status=f[0], heading_solution_type=f[1], gnss_time=timestamp,
                       heading_reported_valid=f[0] == 'SOL_COMPUTED' and f[1] in HEADING_TYPES and
                       baseline is not None and baseline > 0 and heading is not None and timestamp is not None,
                       heading_satellites_tracked=int(f[9]), heading_satellites_used=int(f[10]))
            self._put('uniheading', obj, mono, wall, epoch)

    def fresh_gga(self, mono):
        g = self.data.get('gga')
        if self.fresh('gga', mono) and g['position_reported_valid']:
            return g['sentence']
        return None

    def invalidate(self):
        self.data.clear()
        self.epochs.clear()
        self.gsa.clear()
        self.gsv.clear()
        self.gsv_parts.clear()
        self.seen.clear()
        self.arrivals.clear()
        self.firmware = None

    def gnss_time(self, position, now):
        if position and position.get('gnss_time'):
            return position['gnss_time'], 'GPS_week_ms_minus_receiver_leap_seconds'
        g = self.data.get('gga', {})
        if g.get('tod') is None:
            return None, None
        for source in ('zda','rmc'):
            date = self.data.get(source)
            if self.fresh(source, now) and date['valid'] and abs(tod_difference(g['tod'], date['tod'])) <= 2:
                epoch = dt.datetime.combine(date['date'], dt.time(), UTC) + dt.timedelta(seconds=date['tod'] + tod_difference(g['tod'],date['tod']))
                return epoch.isoformat(timespec='milliseconds').replace('+00:00','Z'), source.upper() + '_date_GGA_time'
        return None, None  # never infer GNSS date from the Jetson clock

    def snapshot(self, mono=None, wall=None, serial_connected=True):
        now = time.monotonic() if mono is None else mono
        wall = time.time() if wall is None else wall
        g = self.data.get('gga', {})
        best = self.data.get('bestpos', {})
        gfresh, bfresh = self.fresh('gga', now), self.fresh('bestpos', now)
        # A current GGA NO_FIX wins over any cached successful proprietary solution.
        coherent = True
        if best.get('gnss_time') and g.get('tod') is not None:
            bdt = dt.datetime.fromisoformat(best['gnss_time'].replace('Z','+00:00'))
            coherent = abs(tod_difference(bdt.hour*3600+bdt.minute*60+bdt.second+bdt.microsecond/1e6,g['tod'])) <= 0.6
        use_best = bfresh and best.get('position_reported_valid') and coherent and (not gfresh or g.get('position_reported_valid'))
        pos = best if use_best else g
        pvalid = bool(serial_connected and (bfresh if use_best else gfresh) and pos.get('position_reported_valid'))
        q = g.get('gga_quality') if gfresh else None
        fallback_fix = {'SINGLE':'SINGLE','PSRDIFF':'DGPS','WAAS':'DGPS','NARROW_INT':'RTK_FIXED',
                        'WIDE_INT':'RTK_FIXED','L1_INT':'RTK_FIXED','L1_FLOAT':'RTK_FLOAT',
                        'IONOFREE_FLOAT':'RTK_FLOAT','NARROW_FLOAT':'RTK_FLOAT'}.get(best.get('solution_type'), 'NO_FIX')
        out = dict(timestamp=utcstamp(wall), position_valid=pvalid, data_valid=pvalid,
                   fix_type=(FIX[q] if q is not None else fallback_fix) if pvalid else 'NO_FIX',
                   gga_quality=q, reported_fix_type=FIX.get(g.get('gga_quality')),
                   position_source=best.get('source') if use_best else ('GGA' if g else None),
                   position_received_at=utcstamp(pos['rx_wall']) if pos else None,
                   position_age_s=round(now-pos['rx_mono'],3) if pos else None,
                   measurement_progress_age_s=round(now-pos['progress_mono'],3) if pos else None,
                   stale=not bool(serial_connected and (bfresh if use_best else gfresh)),
                   satellites_used=pos.get('satellites_used') if (bfresh if use_best else gfresh) else None,
                   satellites_tracked=best.get('satellites_tracked') if bfresh else None,
                   hdop=g.get('hdop') if gfresh else None, diff_age_s=pos.get('diff_age_s') if pvalid else None,
                   gnss_utc_tod=g.get('gnss_utc_tod') if gfresh else None)
        for key in ('latitude_deg','longitude_deg','latitude_decimal','longitude_decimal','altitude_msl_m','geoid_separation_m','ellipsoid_height_m'):
            out[key] = pos.get(key) if pvalid else None
        out['raw_gga'] = {k:v for k,v in g.items() if k.startswith('raw_')}
        out['gnss_time'], out['gnss_time_source'] = self.gnss_time(pos if pvalid else None, now)
        out['gnss_time_valid'] = bool(pvalid and out['gnss_time'])
        if not pvalid:
            out['gnss_time'] = None
        out['system_minus_gnss_s'] = None
        if out['gnss_time_valid']:
            gnss_wall = dt.datetime.fromisoformat(out['gnss_time'].replace('Z','+00:00')).timestamp()
            out['system_minus_gnss_s'] = round(pos['rx_wall']-gnss_wall,3)
        out['clock_consistent_with_gnss'] = None if out['system_minus_gnss_s'] is None else abs(out['system_minus_gnss_s']) < 5
        gst = self.data.get('gst', {})
        use_gst = pvalid and self.fresh('gst',now) and gst.get('tod') is not None and g.get('tod') is not None and abs(tod_difference(gst['tod'],g['tod'])) <= 0.6
        accuracy = best if use_best and pvalid else (gst if use_gst else {})
        for key in ('sigma_lat_m','sigma_lon_m','sigma_alt_m','ellipse_major_std_m','ellipse_minor_std_m','ellipse_orientation_deg'):
            out[key] = accuracy.get(key)
        out['accuracy_source'] = best.get('source') if use_best and pvalid else ('GST' if use_gst else None)
        slat, slon, salt = (out[k] for k in ('sigma_lat_m','sigma_lon_m','sigma_alt_m'))
        out['horizontal_std_rss_m'] = math.hypot(slat,slon) if slat is not None and slon is not None else None
        out['vertical_std_m'] = salt
        out['position_covariance_enu_m2'] = [slon*slon,0,0,0,slat*slat,0,0,0,salt*salt] if all(x is not None for x in (slat,slon,salt)) else None
        out['covariance_type'] = 'DIAGONAL_KNOWN' if out['position_covariance_enu_m2'] else 'UNKNOWN'
        out['accuracy_meaning'] = 'receiver_reported_1sigma; horizontal_RSS=sqrt(sigma_lat^2+sigma_lon^2); geoid_model_uncertainty_unknown; not_external_accuracy'
        hname = 'uniheading' if self.fresh('uniheading',now) else 'ths'
        h = self.data.get(hname, {})
        hvalid = bool(serial_connected and self.fresh(hname,now) and h.get('heading_reported_valid'))
        out.update(heading_valid=hvalid, heading_source=hname.upper() if h else None,
                   heading_deg=h.get('heading_raw_deg') if hvalid else None,
                   heading_raw_deg=h.get('heading_raw_deg'), heading_solution_status=h.get('heading_solution_status'),
                   heading_solution_type=h.get('heading_solution_type'),
                   heading_std_deg=h.get('heading_std_deg') if hvalid else None,
                   baseline_length_m=h.get('baseline_length_m') if self.fresh(hname,now) else None,
                   pitch_deg=h.get('pitch_raw_deg') if hvalid else None,
                   pitch_valid=bool(hvalid and h.get('pitch_raw_deg') is not None),
                   pitch_std_deg=h.get('pitch_std_deg') if hvalid else None,
                   heading_received_at=utcstamp(h['rx_wall']) if h else None,
                   heading_age_s=round(now-h['rx_mono'],3) if h else None,
                   heading_gnss_time=h.get('gnss_time') if hvalid else None,
                   heading_definition='clockwise_true_north_ANT1_to_ANT2',
                   heading_install_yaw_offset_deg=self.heading_offset_deg,
                   baseline_yaw_enu_rad=wrap_radians(math.pi/2-math.radians(h['heading_raw_deg'])) if hvalid else None,
                   body_yaw_enu_rad=None, body_yaw_valid=False)
        if hvalid and self.heading_offset_deg is not None:
            out['body_yaw_enu_rad'] = wrap_radians(out['baseline_yaw_enu_rad']+math.radians(self.heading_offset_deg))
            out['body_yaw_valid'] = True
        course = self.data.get('rmc',{}) if self.fresh('rmc',now) else (self.data.get('vtg',{}) if self.fresh('vtg',now) else {})
        out['course_over_ground_deg'] = course.get('course_over_ground_deg')
        gsas = {k:{j:v for j,v in a.items() if j != 'rx_mono'} for k,a in self.gsa.items() if 0 <= now-a['rx_mono'] <= self.stale_s}
        out['gsa_by_system'] = gsas
        recent_gsa = max((a for a in self.gsa.values() if 0 <= now-a['rx_mono'] <= self.stale_s),key=lambda a:a['rx_mono'],default={})
        out['pdop'], out['vdop'] = recent_gsa.get('pdop'),recent_gsa.get('vdop')
        out['dop_source'] = recent_gsa.get('talker')
        out['satellites_by_signal'] = {k:{j:v for j,v in a.items() if j != 'rx_mono'} for k,a in self.gsv.items() if 0 <= now-a['rx_mono'] <= max(15,self.stale_s)}
        out['firmware'] = self.firmware
        out['message_diagnostics'] = {k:dict(count=self.counts[k],age_s=round(now-t,3),
             observed_period_s=round((self.arrivals[k][-1]-self.arrivals[k][0])/(len(self.arrivals[k])-1),3) if len(self.arrivals[k])>1 else None) for k,t in self.seen.items()}
        out['parser_rejections'] = dict(self.rejected)
        return out


def line_from_fields(fields):
    body = ','.join(fields).encode('ascii')
    check = 0
    for byte in body:
        check ^= byte
    return b'$'+body+b'*%02X' % check
