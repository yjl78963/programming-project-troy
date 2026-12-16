#!/usr/bin/env python3
"""Run existing synthetic checks; record commands, environment and source hashes."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import platform
import re
import subprocess
import tempfile
import time

ROOT = Path(__file__).resolve().parents[1]


def git(*args):
    result = subprocess.run(['git', *args], cwd=ROOT, text=True, capture_output=True)
    return result.stdout.strip() if result.returncode == 0 else None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-root', type=Path, default=Path.home()/'pp_notes/checkpoint')
    args = parser.parse_args()
    args.output_root.mkdir(parents=True, exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix='prototype_', dir=args.output_root))
    notes = out/'notes'
    notes.mkdir()
    env = dict(os.environ, PP_NOTES_DIR=str(notes), PYTHONDONTWRITEBYTECODE='1',
               ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID='91')
    checks = [
        ('fusion_tracking_core', ['bash', 'scripts/check_fusion_tracking_core.sh'], 'FUSION_TRACKING_CORE_CHECK_PASS'),
        ('aeb_core', ['bash', 'scripts/check_aeb_core.sh'], 'AEB_CORE_CHECK_PASS'),
        ('detection_metrics', ['bash', 'scripts/check_detection_metrics.sh'], 'DETECTION_METRICS_CORE_CHECK_PASS'),
        ('driving_metrics', ['bash', 'scripts/check_driving_metrics.sh'], 'DRIVING_METRICS_CORE_CHECK_PASS'),
        ('driving_json', ['bash', 'scripts/check_driving_json.sh'], 'DRIVING_JSON_CHECK_PASS'),
        ('driving_plots', ['bash', 'scripts/check_driving_plots.sh'], 'DRIVING_PLOTS_CHECK_PASS'),
    ]
    for name, marker in [('supervisor', 'SUPERVISOR_ROS_CHECK_PASS'),
                         ('health', 'HEALTH_ROS_CHECK_PASS'), ('zone', 'ZONE_ROS_CHECK_PASS'),
                         ('zone_info', 'ZONE_INFO_ROS_CHECK_PASS')]:
        checks.append((name+'_ros', ['/usr/bin/python3', 'scripts/check_'+name+'_ros.py',
                                    '--output-root', str(notes)], marker))
    for name, marker, extra in [
        ('risk_ros', 'RISK_ROS_CHECK_PASS', []),
        ('fusion_ros', 'FUSION_ROS_CHECK_PASS', []),
        ('aeb_ros', 'AEB_ROS_CHECK_PASS', []),
        ('pipeline_ros', 'PIPELINE_ROS_CHECK_PASS', []),
        ('bag_roundtrip', 'BAG_ROUNDTRIP_CHECK_PASS', []),
        ('bag_recompute', 'BAG_RECOMPUTE_CHECK_PASS', []),
        ('multiprocess', 'MULTIPROCESS_CHECK_PASS', []),
        ('bag_input_audit', 'BAG_INPUT_AUDIT_PASS', ['--self-check', '--source-notes', str(notes)]),
        ('detection_bag', 'DETECTION_BAG_CHECK_PASS', []),
        ('driving_bags', 'DRIVING_BAG_CHECK_PASS', []),
        ('mcap_reader', 'MCAP_READER_SELF_CHECK_PASS', ['--self-check']),
    ]:
        checks.append((name, ['bash', 'scripts/check_'+name+'.sh', *extra], marker))
    hashes = {}
    for folder in ('src', 'scripts'):
        for path in sorted((ROOT/folder).rglob('*')):
            if path.is_file() and not any(p == '__pycache__' or p.endswith('.egg-info') for p in path.parts):
                hashes[str(path.relative_to(ROOT))] = hashlib.sha256(path.read_bytes()).hexdigest()
    report = dict(scope='synthetic prototype reproducibility; no CARLA or external recording',
                  environment=dict(python=platform.python_version(), os=platform.platform(),
                                   ros_distro=os.environ.get('ROS_DISTRO'), cwd=str(ROOT)),
                  code_commit=git('rev-parse', 'HEAD'), git_status=git('status', '--porcelain'),
                  host_code_commit=os.environ.get('CHECKPOINT_HOST_COMMIT'),
                  host_worktree_uncommitted=os.environ.get('CHECKPOINT_HOST_DIRTY'),
                  source_sha256=hashes, data='generated synthetic fixtures only', checks=[],
                  external_mcap_evaluated=False, real_sensor_accuracy_evaluated=False,
                  carla_closed_loop_evaluated=False)
    for name, command, marker in checks:
        start = time.monotonic()
        if name in ('bag_recompute', 'multiprocess', 'bag_input_audit') and not any(
                c['name'] == 'bag_roundtrip' and c['status'] == 'passed' for c in report['checks']):
            report['checks'].append(dict(name=name, command=command, status='not_run',
                                         reason='bag_roundtrip prerequisite failed'))
            continue
        try:
            result = subprocess.run(command, cwd=ROOT, env=env, text=True,
                                    stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=120)
            output, code = result.stdout, result.returncode
        except subprocess.TimeoutExpired as error:
            output = (error.stdout or b'')
            if isinstance(output, bytes): output = output.decode(errors='replace')
            code = 124
        (out/(name+'.log')).write_text(output)
        passed = code == 0 and marker in output.splitlines()
        report['checks'].append(dict(name=name, command=command, exit_code=code,
            status='passed' if passed else 'failed', expected_marker=marker,
            test_counts=re.findall(r'Ran (\d+) tests?', output),
            duration_s=round(time.monotonic()-start, 3), log=name+'.log'))
        print(('PASS ' if passed else 'FAIL ')+name, flush=True)
        if not passed: print('\n'.join(output.splitlines()[-12:]), flush=True)
        (out/'summary.json').write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n')
    passed = all(c['status'] == 'passed' for c in report['checks'])
    report['status'] = 'passed' if passed else 'failed'
    (out/'summary.json').write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n')
    print('RESULT_DIR='+str(out), flush=True)
    print('PROTOTYPE_CHECKPOINT_CHECK_PASS' if passed else 'PROTOTYPE_CHECKPOINT_CHECK_FAIL', flush=True)
    return 0 if passed else 1


if __name__ == '__main__':
    raise SystemExit(main())
