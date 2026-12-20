#!/usr/bin/env python3
"""Build map georeference + alignment artifacts from a recorded mapping session.

Only REAL_MAPPING_SESSION data from an explicitly outdoor session can become VALID.
SIMULATION_ONLY sessions produce SIMULATION_ONLY test artifacts only.
"""
import argparse
import datetime
import json
import math
import shutil
import sys
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]
PKG = ROOT / 'rtk_stage1_ws' / 'src' / 'rtk_stage1'
if PKG.is_dir() and str(PKG) not in sys.path:
    sys.path.insert(0, str(PKG))

from rtk_stage1 import DATA_SOURCE_DIAGNOSTIC, DATA_SOURCE_MAPPING, DATA_SOURCE_SIMULATION, OUTDOOR_ONLY_RULE
from rtk_stage1 import extrinsics as ext_mod
from rtk_stage1 import georeference as geo_mod
from rtk_stage1 import session_io
from rtk_stage1 import time_sync
from rtk_stage1.png_preview import write_scatter_png
from rtk_stage1.time_sync import format_iso_utc, parse_iso_utc
from rtk_stage1.trajectory_io import export_lio_csv, export_matched_csv, export_rtk_csv, read_jsonl
from rtk_stage1.transforms import quat_to_rotmat


def utc_now():
    return datetime.datetime.utcnow().strftime('%Y-%m-%dT%H:%M:%S.%f')[:-3] + 'Z'


def load_defaults():
    path = ROOT / 'rtk_stage1' / 'config' / 'stage1_defaults.yaml'
    if path.is_file():
        return yaml.safe_load(path.read_text()) or {}
    return {}


def parse_origin(text):
    parts = [float(v) for v in str(text).split(',')]
    if len(parts) != 3:
        raise ValueError('origin must be lat,lon,ellipsoid_height')
    return tuple(parts)


def build_from_session(session_dir, recorder_dir=None, extrinsics_path=None, pcd_path=None,
                       out_dir=None, map_id=None, map_version=None, origin_geodetic=None,
                       metadata_override=None, write_outputs=True, allow_assumed_extrinsics=True):
    session = Path(session_dir)
    rec = Path(recorder_dir) if recorder_dir else session / 'recorded'
    out = Path(out_dir) if out_dir else session
    out.mkdir(parents=True, exist_ok=True)
    defaults = load_defaults()
    meta = {}
    meta_path = session / 'metadata.json'
    if meta_path.is_file():
        try:
            meta = json.loads(meta_path.read_text())
        except ValueError:
            meta = {}
    if metadata_override:
        meta.update(metadata_override)
    data_source = meta.get('data_source')
    mapping_session = meta.get('mapping_session')
    outdoor_session = bool(meta.get('outdoor_session', False))
    if not data_source:
        raise SystemExit('session metadata.json missing data_source')
    if data_source == DATA_SOURCE_MAPPING and not outdoor_session:
        raise SystemExit(OUTDOOR_ONLY_RULE + ' (outdoor_session must be true for REAL_MAPPING_SESSION)')
    map_id = map_id or meta.get('map_id') or 'unnamed_map'
    map_version = map_version or meta.get('map_version') or utc_now()
    if extrinsics_path is None:
        extrinsics_path = ROOT / 'rtk_stage1/config/gnss_extrinsics.yaml'
    extr_path = Path(extrinsics_path)
    extr_doc = ext_mod.load_extrinsics(extr_path)
    extr_meta = dict(path=str(extr_path), sha256=geo_mod.sha256_file(extr_path),
                     status=str(extr_doc.get('status')),
                     simulation_only=bool(extr_doc.get('simulation_only', False)))
    lio_samples = session_io.load_lio_samples(rec)
    gnss_samples, origin, origin_info = session_io.load_gnss_samples(rec, origin_geodetic)
    if origin is None:
        raise SystemExit('unable to determine ENU origin; pass --origin-geodetic lat,lon,ellipsoid_height')
    if pcd_path is None:
        for candidate in (session / 'lite3.pcd', session / 'lio_map.pcd',
                          session / 'lio_indoor_static.pcd'):
            if candidate.is_file():
                pcd_path = candidate
                break
    time_cfg = dict((defaults.get('time_sync') or {}))
    reg_cfg = dict((defaults.get('registration') or {}))
    doc = geo_mod.build_georeference(
        map_id=map_id, map_version=map_version, pcd_path=str(pcd_path) if pcd_path else None,
        map_frame='map', origin_geodetic=origin, lio_samples=lio_samples,
        gnss_samples=gnss_samples, data_source=data_source,
        mapping_session=mapping_session, outdoor_session=outdoor_session,
        extrinsics_doc=extr_doc, extrinsics_meta=extr_meta,
        registration_config=reg_cfg, time_config=time_cfg, require_pcd_sha=True,
        allow_assumed_extrinsics=allow_assumed_extrinsics)
    doc['notes'].append('origin_source: %s' % origin_info.get('origin_source'))
    if not write_outputs:
        return doc, dict(reg_cfg=reg_cfg, time_cfg=time_cfg, lio=lio_samples,
                         gnss=gnss_samples, extrinsics=extr_doc, extrinsics_path=str(extr_path),
                         recorder_dir=str(rec), session_dir=str(session), out_dir=str(out))
    geo_mod.write_georeference_yaml(doc, out / 'map_georeference.yaml')
    report = dict(
        schema_version='rtk-stage1/alignment_report/1', generated_at_utc=utc_now(),
        map_id=map_id, map_version=map_version, data_source=data_source,
        mapping_session=mapping_session, outdoor_session=outdoor_session,
        simulation_only=doc.get('simulation_only'), georeference_eligible=doc.get('georeference_eligible'),
        georeference_status=doc['status'], rejection_reasons=doc.get('rejection_reasons', []),
        enu_origin=dict(latitude_deg=origin[0], longitude_deg=origin[1], height_ellipsoid_m=origin[2],
                        source=origin_info.get('origin_source')),
        map_to_enu=doc.get('map_to_enu'), enu_to_map=doc.get('enu_to_map'),
        extrinsics=doc.get('extrinsics'), time_sync=doc.get('time_sync'),
        registration=doc.get('registration'), input_counts=origin_info,
    )
    (out / 'alignment_report.json').write_text(json.dumps(report, indent=2, ensure_ascii=False) + '\n')
    export_lio_csv(read_jsonl(rec / 'odometry.jsonl'), out / 'lio_trajectory.csv')
    export_rtk_csv(gnss_samples, out / 'rtk_trajectory.csv', data_source=data_source,
                   mapping_session=mapping_session,
                   georeference_eligible=bool(doc.get('georeference_eligible')))
    shutil.copyfile(extr_path, out / 'gnss_extrinsics.yaml')
    # preserve PCD bytes unchanged
    if pcd_path and Path(pcd_path).is_file():
        dest_pcd = out / 'lite3.pcd'
        src_pcd = Path(pcd_path)
        if src_pcd.resolve() != dest_pcd.resolve():
            shutil.copyfile(src_pcd, dest_pcd)
        if geo_mod.sha256_file(dest_pcd) != geo_mod.sha256_file(src_pcd):
            raise SystemExit('copied PCD hash mismatch')
        doc_pcd_sha = geo_mod.sha256_file(dest_pcd)
        if (doc.get('pcd') or {}).get('sha256') and doc['pcd']['sha256'] != doc_pcd_sha:
            raise SystemExit('georeference PCD sha mismatch after copy')
    # matched trajectory + preview when registration succeeded
    reg = doc.get('registration') or {}
    if reg.get('success') and doc.get('map_to_enu'):
        tr = ext_mod.get_transforms(extr_doc, allow_simulation=(data_source == DATA_SOURCE_SIMULATION))
        prepared = []
        for s in lio_samples:
            Rm = quat_to_rotmat(s.get('orientation', [0, 0, 0, 1]))
            pos_eq = ext_mod.antenna_equivalent_map_point(s['position'], Rm, tr)
            prepared.append(dict(s, position=pos_eq.tolist()))
        mres = time_sync.match_gnss_to_lio(prepared, gnss_samples, time_cfg)
        reg_view = dict(R=doc['map_to_enu']['rotation_matrix'],
                        t=doc['map_to_enu']['translation_m'],
                        config=reg_cfg)
        export_matched_csv(mres['matches'], reg_view, out / 'matched_trajectory.csv')
        R = np.asarray(doc['map_to_enu']['rotation_matrix'], dtype=float)
        t = np.asarray(doc['map_to_enu']['translation_m'], dtype=float)
        transformed = [(R @ np.asarray(m['position_map']) + t).tolist() for m in mres['matches']]
        rtk = [m['position_enu'] for m in mres['matches']]
        write_scatter_png(out / 'alignment_preview.png', [
            {'points': rtk, 'color': (220, 60, 60)},
            {'points': transformed, 'color': (60, 120, 220)},
        ])
    return doc, report


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--session-dir', required=True)
    ap.add_argument('--recorder-dir', default='')
    ap.add_argument('--extrinsics', default='')
    ap.add_argument('--pcd', default='')
    ap.add_argument('--out-dir', default='')
    ap.add_argument('--map-id', default='')
    ap.add_argument('--map-version', default='')
    ap.add_argument('--origin-geodetic', default='', help='lat,lon,ellipsoid_height (optional)')
    ap.add_argument('--data-source', default='', help='override metadata data_source')
    ap.add_argument('--outdoor', action='store_true', help='mark session as outdoor (required for real mapping)')
    ap.add_argument('--mapping-session', default='')
    ap.add_argument('--strict-extrinsics', action='store_true',
                    help='Refuse UNCONFIRMED extrinsics instead of assumed-zero mode')
    args = ap.parse_args(argv)
    override = {}
    if args.data_source:
        override['data_source'] = args.data_source
    if args.outdoor:
        override['outdoor_session'] = True
    if args.mapping_session:
        override['mapping_session'] = args.mapping_session
    origin = parse_origin(args.origin_geodetic) if args.origin_geodetic else None
    doc, report = build_from_session(
        args.session_dir, recorder_dir=args.recorder_dir or None,
        extrinsics_path=args.extrinsics or None, pcd_path=args.pcd or None,
        out_dir=args.out_dir or None, map_id=args.map_id or None,
        map_version=args.map_version or None, origin_geodetic=origin,
        metadata_override=override or None,
        allow_assumed_extrinsics=not args.strict_extrinsics)
    summary = dict(status=doc['status'], valid=doc.get('valid'),
                   valid_for_simulation_test=doc.get('valid_for_simulation_test'),
                   rejection_reasons=doc.get('rejection_reasons', []),
                   data_source=doc.get('data_source'),
                   out_dir=args.out_dir or args.session_dir)
    print(json.dumps(summary, indent=2, ensure_ascii=False))
    return 0 if doc['status'] in ('VALID', 'SIMULATION_ONLY') else 1


if __name__ == '__main__':
    raise SystemExit(main())
