#!/usr/bin/env python3
"""Offline self-test: unit tests + SIMULATION_ONLY end-to-end algorithm validation."""
import argparse
import datetime
import io
import json
import os
import sys
import unittest
from pathlib import Path


def _find_project_root():
    env = os.environ.get('LITE3_PROJECT_ROOT')
    candidates = []
    if env:
        candidates.append(Path(env))
    here = Path(__file__).resolve()
    candidates.extend(here.parents)
    candidates.append(Path.cwd())
    for base in candidates:
        if (base / 'rtk_stage1' / 'config' / 'gnss_extrinsics_sim.yaml').is_file():
            return base
        if (base / 'config' / 'gnss_extrinsics_sim.yaml').is_file():
            return base.parent
    return None


def run_tests(tests_dir):
    loader = unittest.TestLoader()
    stream = io.StringIO()
    runner = unittest.TextTestRunner(stream=stream, verbosity=0)
    suite = loader.discover(str(tests_dir), pattern='test_*.py')
    result = runner.run(suite)
    names = []

    def walk(item):
        if isinstance(item, unittest.TestSuite):
            for child in item:
                walk(child)
        else:
            names.append(str(item))
    walk(suite)
    return dict(
        tests_run=result.testsRun,
        failures=len(result.failures),
        errors=len(result.errors),
        skipped=len(result.skipped),
        success=result.wasSuccessful(),
        test_names=names,
        failure_details=[dict(test=str(t), trace=trace) for t, trace in
                         result.failures + result.errors],
    )


def main(args=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--output-dir', default='')
    ap.add_argument('--tests-dir', default='')
    ap.add_argument('--extrinsics-sim', default='')
    ap.add_argument('--skip-unit-tests', action='store_true')
    ns = ap.parse_args(args)
    root = _find_project_root()
    stamp = datetime.datetime.utcnow().strftime('%Y%m%dT%H%M%SZ')
    outdir = Path(ns.output_dir) if ns.output_dir else (
        (root / 'rtk_stage1' / 'results' / ('self_test_' + stamp)) if root else Path.cwd() / 'self_test')
    outdir.mkdir(parents=True, exist_ok=True)
    tests_dir = Path(ns.tests_dir) if ns.tests_dir else (root / 'rtk_stage1' / 'tests' if root else None)
    ext_sim = Path(ns.extrinsics_sim) if ns.extrinsics_sim else (root / 'rtk_stage1' / 'config' / 'gnss_extrinsics_sim.yaml' if root else None)
    if ext_sim is None or not ext_sim.is_file():
        raise SystemExit('gnss_extrinsics_sim.yaml not found; pass --extrinsics-sim')
    from . import simulation
    report = dict(
        schema_version='rtk-stage1/self_test_report/1',
        generated_at_utc=datetime.datetime.utcnow().strftime('%Y-%m-%dT%H:%M:%S.%f')[:-3] + 'Z',
        data_source='SIMULATION_ONLY', simulation_only=True, georeference_eligible=False,
        output_dir=str(outdir),
        unit_tests=None,
    )
    if not ns.skip_unit_tests and tests_dir and tests_dir.is_dir():
        report['unit_tests'] = run_tests(tests_dir)
    sim_report, data, doc = simulation.run_simulation_scenario(ext_sim, outdir=str(outdir))
    gates = simulation.run_gate_checks(data, ext_sim)
    report['simulation_e2e'] = sim_report
    report['state_machine_gates'] = gates
    report['files'] = sorted(p.name for p in outdir.iterdir() if p.is_file())
    ok = True
    if report['unit_tests'] is not None:
        ok = ok and report['unit_tests']['success']
    ok = ok and sim_report.get('success') is True
    ok = ok and all(v.get('ok') for v in gates.values())
    report['success'] = bool(ok)
    (outdir / 'self_test_report.json').write_text(json.dumps(report, indent=2, ensure_ascii=False) + '\n')
    summary = dict(success=report['success'],
                   unit_tests=(None if report['unit_tests'] is None else
                               dict(tests_run=report['unit_tests']['tests_run'],
                                    failures=report['unit_tests']['failures'],
                                    errors=report['unit_tests']['errors'],
                                    success=report['unit_tests']['success'])),
                   simulation_status=sim_report.get('georeference_status'),
                   errors=sim_report.get('errors'),
                   residuals=sim_report.get('residuals'),
                   initial_pose=({k: sim_report['initial_pose_simulation'].get(k) for k in
                                  ('status', 'position_error_m', 'orientation_error_deg', 'base_enu_error_m')}
                                 if sim_report.get('initial_pose_simulation') else None),
                   gates={k: v.get('ok') for k, v in gates.items()},
                   report=str(outdir / 'self_test_report.json'),
                   files=report['files'])
    print(json.dumps(summary, indent=2, ensure_ascii=False))
    return 0 if report['success'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
