#!/usr/bin/env python3
"""Run AEB first, then the presentation checks; produce one preparation report."""
import argparse
import hashlib
from html import escape
import importlib
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def baseline():
    manifest = json.loads((ROOT/'scripts/presentation_baseline.json').read_text())
    aeb_manifest = json.loads((ROOT/'scripts/p0_aeb_baseline.json').read_text())
    required = dict(manifest['required_source_sha256'])
    required.update(aeb_manifest['required_source_sha256'])
    watched = {}
    for name, digest in required.items():
        path = ROOT/name
        allowed = {digest, *manifest.get('reviewed_comment_only_sha256', {}).get(name, [])}
        require(not path.is_symlink() and path.is_file(), 'SOURCE_MISSING_OR_SYMLINK:' + name)
        actual = sha(path)
        require(actual in allowed, 'SOURCE_CHANGED:' + name)
        watched[name] = actual
    modules = {}
    for name in ('pp_safety.aeb_speed_trial', 'pp_planning.supervisor_startup_trial',
                 'pp_planning.presentation_risk', 'pp_tracking.presentation_fusion',
                 'pp_integration.risk_ctx', 'pp_integration.fusion_ctx'):
        package, relative = name.split('.', 1)
        expected = ROOT/'src'/package/package/(relative.replace('.', '/') + '.py')
        module = importlib.import_module(name)
        actual = Path(module.__file__).resolve()
        require(actual == expected.resolve(), 'MODULE_FROM_DIFFERENT_WORKSPACE:' + name)
        modules[name] = str(actual)
        watched[str(expected.relative_to(ROOT))] = sha(expected)
    for name in ('scripts/presentation_baseline.json', 'scripts/p0_aeb_baseline.json',
                 'scripts/check_p0_aeb_ros.py', 'scripts/check_presentation_ros.py',
                 'scripts/check_aeb_yaw_profile_ros.py', 'src/pp_bringup/config/aeb_straight_trial.yaml',
                 'src/pp_bringup/launch/p0_aeb_trial.launch.py',
                 'scripts/run_presentation_checks.sh', 'scripts/check_research_priority.py',
                 'src/pp_planning/pp_planning/presentation_yield.py',
                 'src/pp_tracking/pp_tracking/presentation_range.py',
                 'src/pp_planning/test/test_presentation_yield.py',
                 'src/pp_tracking/test/test_presentation_range.py',
                 'src/pp_bringup/launch/presentation_trial.launch.py'):
        watched[name] = sha(ROOT/name)
    return watched, modules


def passed_report(path, case_count):
    require(path.is_file() and path.stat().st_size <= 4_000_000, 'REPORT_MISSING_OR_TOO_LARGE')
    result = json.loads(path.read_text())
    cases = result.get('cases', [])
    require(result.get('status') == 'passed' and result.get('case_count') == case_count
            and len(cases) == case_count and len({c['name'] for c in cases}) == case_count
            and all(c.get('status') == 'passed' for c in cases), 'CHECK_CASES_NOT_PASSED')
    return result


def run_step(name, command, folder, expected_cases, out, environment):
    print('RESEARCH_PRIORITY_STAGE=' + name, flush=True)
    log = out/(name + '.log')
    with log.open('w') as stream:
        process = subprocess.run(command, cwd=ROOT, env=environment, stdout=stream,
                                 stderr=subprocess.STDOUT)
    require(process.returncode == 0, 'CHECK_FAILED:' + name + ':LOG_FILE=' + str(log))
    paths = list(folder.glob('*/summary.json'))
    require(len(paths) == 1, 'CHECK_REPORT_AMBIGUOUS:' + name)
    result = passed_report(paths[0], expected_cases)
    return dict(name=name, status='passed', case_count=result['case_count'],
                summary=str(paths[0]), summary_sha256=sha(paths[0]), log=str(log))


def run(out, result):
    require(os.environ.get('ROS_DOMAIN_ID') == '89' and os.environ.get('ROS_LOCALHOST_ONLY') == '1',
            'USE_RESEARCH_PRIORITY_SHELL_RUNNER')
    watched, modules = baseline()
    result.update(source_sha256=watched, imported_modules=modules,
                  workspace_git_head=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
                  python=sys.executable, ros_domain_id=89, ros_localhost_only=True)
    env = dict(os.environ, PRESENTATION_PYTHON=sys.executable)
    aeb = out/'aeb'
    result['steps'].append(run_step('aeb_first', [sys.executable, '-u', str(ROOT/'scripts/check_p0_aeb_ros.py'),
        '--output-root', str(aeb)], aeb, 13, out, env))
    yaw = out/'aeb_yaw'
    result['steps'].append(run_step('aeb_yaw_profile', [sys.executable, '-u', str(ROOT/'scripts/check_aeb_yaw_profile_ros.py'),
        '--output-root', str(yaw)], yaw, 9, out, env))
    presentation = out/'presentation'
    env['PRESENTATION_OUTPUT_ROOT'] = str(presentation)
    result['steps'].append(run_step('presentation', ['bash', str(ROOT/'scripts/run_presentation_checks.sh')],
                                   presentation, 4, out, env))
    text = (out/'presentation.log').read_text()
    counts = [int(n) for n in re.findall(r'Ran (\d+) tests? in ', text)]
    require(counts == [14, 8], 'PRESENTATION_PURE_TEST_COUNTS_CHANGED')
    require(all(sha(ROOT/p) == digest for p,digest in watched.items()), 'SOURCE_CHANGED_DURING_CHECKS')
    result.update(status='passed', aeb_ros_cases=13, aeb_yaw_profile_ros_cases=9,
                  presentation_pure_cases=dict(timed_yield=14, range_omission=8),
                  presentation_ros_cases=4, source_unchanged=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-root', type=Path, default=Path.home()/'pp_notes/research_priority')
    args = parser.parse_args()
    args.output_root = args.output_root.expanduser()
    args.output_root.mkdir(parents=True, exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix='research_priority_', dir=args.output_root))
    result = dict(status='error', steps=[], synthetic_inputs=True,
                  CARLA_started=False, C3_inference_run=False, real_braking_validated=False,
                  closed_loop_verified=False,
                  scope='AEB-first synthetic preparation checks; live closed-loop confirmation remains separate')
    try:
        run(out, result)
        code = 0
    except Exception as error:
        result['error'] = str(error)
        code = 1
    (out/'summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    page = '<meta charset="utf-8"><h1>AEB 우선 통합 사전검사</h1><p>합성 입력으로 AEB를 먼저 확인하고 양보·Fusion 검사를 이어 실행합니다. 실제 CARLA 출발·제동은 별도 확인합니다.</p>'
    page += '<p>상태: ' + escape(result['status']) + '</p><table border="1"><tr><th>순서</th><th>상태</th><th>ROS 사례</th></tr>'
    for step in result['steps']:
        page += '<tr>' + ''.join('<td>'+escape(str(step[key]))+'</td>' for key in ('name','status','case_count')) + '</tr>'
    page += '</table>'
    if code == 0:
        page += '<p>AEB ROS 13개 · 직선 yaw 설정 ROS 9개 · 양보 로직 14개 · 범위 로직 8개 · 후속 ROS 4개 통과.</p>'
    else:
        page += '<pre>' + escape(result.get('error','')) + '</pre>'
    (out/'index.html').write_text(page)
    print('REPORT_HTML='+str(out/'index.html')+'\nRESULT_DIR='+str(out)+'\n'+
          ('RESEARCH_PRIORITY_CHECK_PASS' if code == 0 else 'RESEARCH_PRIORITY_CHECK_FAIL'), flush=True)
    return code


if __name__ == '__main__':
    raise SystemExit(main())
