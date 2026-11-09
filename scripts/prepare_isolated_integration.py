#!/usr/bin/env python3
"""Prepare and check a separate source workspace on the current laptop."""
import argparse
import hashlib
from html import escape
import json
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import tempfile


CONTROL = 'f0494ebe590428d60d75705ca570b2e7653aedd4'
REMOTE = 'https://github.com/yjl78963/programming-project-troy.git'


def require(condition, message):
    if not condition:
        raise ValueError(message)


def digest(data):
    return hashlib.sha256(data).hexdigest()


def git(repo, *args):
    return subprocess.check_output(['git', '-C', str(repo), *args],
                                   env=dict(os.environ, GIT_OPTIONAL_LOCKS='0'))


def snapshot(repo):
    names = set(git(repo, 'ls-files', '-z').decode().split('\0'))
    names.update(git(repo, 'ls-files', '--others', '--exclude-standard', '-z', '--',
                     'src', 'scripts', 'docs', 'scenarios').decode().split('\0'))
    files = {}
    for name in sorted(names - {''}):
        path = repo/name
        if path.is_symlink():
            files[name] = {'symlink': os.readlink(path)}
        elif path.is_file():
            files[name] = {'sha256': digest(path.read_bytes())}
        elif not path.exists():
            files[name] = {'missing': True}
        else:
            raise ValueError('SOURCE_NOT_REGULAR_FILE:' + name)
    return dict(files=files, head=git(repo, 'rev-parse', 'HEAD').decode().strip(),
                status_sha256=digest(git(repo, 'status', '--porcelain=v1', '-z',
                                         '--untracked-files=all')))


def fetch(repo, source, revision, log):
    process = subprocess.run(['git', '-C', str(repo), 'fetch', '--no-tags', '--quiet',
                              str(source), revision], stdout=log, stderr=log)
    require(process.returncode == 0, 'FETCH_FAILED:' + revision + ':see setup.log')


def prepare(args, out, result):
    source = args.source.resolve()
    require(re.fullmatch('[0-9a-f]{40}', args.revision), 'FULL_COMMIT_SHA_REQUIRED')
    require(Path(git(source, 'rev-parse', '--show-toplevel').decode().strip()).resolve() == source,
            'SOURCE_MUST_BE_REPOSITORY_ROOT')
    require(not out.is_relative_to(source), 'OUTPUT_MUST_BE_OUTSIDE_SOURCE_REPOSITORY')
    require(git(source, 'rev-parse', args.revision + '^{commit}').decode().strip() == args.revision,
            'REVISION_NOT_AVAILABLE')
    require(git(source, 'show', args.revision + ':scripts/prepare_isolated_integration.py') ==
            Path(__file__).read_bytes(), 'BOOTSTRAP_DIFFERS_FROM_PINNED_REVISION')
    overlay = source/'install/setup.bash'
    require(overlay.is_file(), 'EXISTING_ROS_OVERLAY_MISSING:' + str(overlay))
    require(args.ros_setup.is_file(), 'ROS_SETUP_MISSING:' + str(args.ros_setup))
    require(args.python.is_file() and os.access(args.python, os.X_OK),
            'PYTHON_MISSING_OR_NOT_EXECUTABLE:' + str(args.python))
    before = snapshot(source)
    (out/'original_before.json').write_text(json.dumps(before, indent=2) + '\n')
    result.update(source_repository=str(source), revision=args.revision,
                  control_revision=CONTROL, original_overlay=str(overlay),
                  original_overlay_setup_sha256=digest(overlay.read_bytes()))
    try:
        workspace = out/'workspace'
        workspace.mkdir()
        result['workspace'] = str(workspace)
        with (out/'setup.log').open('w') as log:
            subprocess.run(['git', 'init', '--quiet', str(workspace)], check=True,
                           stdout=log, stderr=log)
            fetch(workspace, source, args.revision, log)
            has_control = subprocess.run(['git', '-C', str(source), 'cat-file', '-e',
                                          CONTROL + '^{commit}'],
                                         stdout=log, stderr=log).returncode == 0
            fetch(workspace, source if has_control else REMOTE, CONTROL, log)
            subprocess.run(['git', '-C', str(workspace), 'checkout', '--detach', '--quiet',
                            args.revision], check=True, stdout=log, stderr=log)
        manifest = json.loads((workspace/'scripts/presentation_baseline.json').read_text())
        require(manifest['control_commit'] == CONTROL, 'CONTROL_BASELINE_CHANGED')
        entries = git(workspace, 'ls-tree', '-r', CONTROL, '--', 'src/pp_integration',
                      'src/pp_bringup/launch/integ.launch.py').decode().splitlines()
        added = {}
        for entry in entries:
            metadata, name = entry.split('\t', 1)
            require(metadata.split()[:2] == ['100644', 'blob'], 'CONTROL_NOT_REGULAR_FILE:' + name)
            require('..' not in Path(name).parts and not Path(name).is_absolute(), 'INVALID_CONTROL_PATH')
            target = workspace/name
            require(not target.exists() and not target.is_symlink(), 'CONTROL_TARGET_ALREADY_EXISTS:' + name)
            data = git(workspace, 'show', CONTROL + ':' + name)
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_bytes(data)
            added[name] = digest(data)
        require('src/pp_integration/pp_integration/__init__.py' in added, 'CONTROL_PACKAGE_MISSING')
        for name, expected in manifest['required_source_sha256'].items():
            require((workspace/name).is_file() and digest((workspace/name).read_bytes()) == expected,
                    'ISOLATED_BASELINE_CHANGED:' + name)
        result['materialized_control_sha256'] = added
        # Only this generated shim is written. The existing overlay is sourced, never rebuilt.
        (workspace/'install').mkdir()
        (workspace/'install/setup.bash').write_text('source ' + shlex.quote(str(overlay)) + '\n')
        prefixes = [str(p) for p in sorted((workspace/'src').iterdir()) if (p/p.name).is_dir()]
        command = ['bash', str(workspace/'scripts/run_research_priority_checks.sh')]
        runner = out/'run_checks.sh'
        runner.write_text('set -e\nsource ' + shlex.quote(str(args.ros_setup)) + '\nsource ' +
                          shlex.quote(str(overlay)) + '\nexport PYTHONPATH=' +
                          shlex.quote(':'.join(prefixes)) + ':"${PYTHONPATH:-}"\nexec ' +
                          shlex.join(command) + '\n')
        env = dict(os.environ, PRESENTATION_PYTHON=str(args.python),
                   RESEARCH_PRIORITY_OUTPUT_ROOT=str(out/'checks'),
                   PYTHONDONTWRITEBYTECODE='1', ROS_DOMAIN_ID='89', ROS_LOCALHOST_ONLY='1')
        print('ISOLATED_WORKSPACE=' + str(workspace), flush=True)
        print('ISOLATED_STAGE=aeb_then_yield_and_fusion', flush=True)
        with (out/'checks.log').open('w') as log:
            process = subprocess.run(['bash', str(runner)], cwd=workspace, env=env,
                                     stdout=log, stderr=subprocess.STDOUT)
        paths = list((out/'checks').glob('research_priority_*/summary.json'))
        require(len(paths) == 1, 'CHECK_REPORT_MISSING_OR_AMBIGUOUS:see checks.log')
        child = json.loads(paths[0].read_text())
        result.update(check_summary=str(paths[0]), check_summary_sha256=digest(paths[0].read_bytes()))
        require(process.returncode == 0 and child.get('status') == 'passed',
                'ISOLATED_CHECK_FAILED:' + child.get('error', 'see checks.log'))
        require(child.get('aeb_ros_cases') == 13 and child.get('aeb_yaw_profile_ros_cases') == 9 and
                child.get('presentation_ros_cases') == 4 and
                child.get('presentation_pure_cases') == {'timed_yield': 14, 'range_omission': 8} and
                child.get('source_unchanged') is True, 'CHECK_COUNTS_OR_SOURCE_CHANGED')
        result.update(aeb_ros_cases=13, aeb_yaw_profile_ros_cases=9, presentation_ros_cases=4,
                      presentation_pure_cases=child['presentation_pure_cases'])
    finally:
        after = snapshot(source)
        (out/'original_after.json').write_text(json.dumps(after, indent=2) + '\n')
        result['original_source_unchanged'] = before == after
        require(before == after, 'ORIGINAL_SOURCE_CHANGED_DURING_CHECKS:compare original_before/after.json')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('revision')
    parser.add_argument('--source', type=Path, default=Path.cwd())
    parser.add_argument('--output-root', type=Path, default=Path.home()/'pp_notes/isolated_integration')
    parser.add_argument('--python', type=Path, default=Path.home()/'pp_venvs/detector_cpu/bin/python')
    parser.add_argument('--ros-setup', type=Path, default=Path('/opt/ros/humble/setup.bash'))
    args = parser.parse_args()
    args.source = args.source.expanduser().resolve()
    args.python = args.python.expanduser().absolute()  # Preserve the virtualenv executable path.
    args.ros_setup = args.ros_setup.expanduser().resolve()
    args.output_root = args.output_root.expanduser().resolve()
    # Do not create even an output folder in the user's source checkout.
    require(not args.output_root.is_relative_to(args.source), 'OUTPUT_MUST_BE_OUTSIDE_SOURCE_REPOSITORY')
    args.output_root.mkdir(parents=True, exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix='isolated_', dir=args.output_root))
    result = dict(status='error', synthetic_inputs=True, CARLA_started=False,
                  C3_inference_run=False, original_workspace_rebuilt=False,
                  scope='Separate source workspace on the same laptop; synthetic ROS checks only')
    try:
        prepare(args, out, result)
        result['status'] = 'passed'
        code = 0
    except Exception as error:
        result['error'] = str(error)
        code = 1
    (out/'summary.json').write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n')
    page = '<meta charset="utf-8"><h1>현재 노트북 별도 폴더 통합 검사</h1><p>상태: ' + escape(result['status']) + '</p>'
    if code == 0:
        page += '<p>AEB ROS 13개, 직선 yaw 설정 ROS 9개, 양보 로직 14개, 범위 로직 8개, 후속 ROS 4개 통과. 기존 소스 보존 확인.</p>'
    else:
        page += '<pre>' + escape(result.get('error', '')) + '</pre>'
    page += '<p>CARLA·C3 실제 실행 및 폐루프 주행 검증은 별도 단계입니다.</p>'
    if result.get('check_summary'):
        relative = Path(result['check_summary']).relative_to(out).parent/'index.html'
        page += '<a href="' + escape(str(relative), quote=True) + '">단계별 검사 결과</a>'
    (out/'index.html').write_text(page)
    print('REPORT_HTML=' + str(out/'index.html') + '\nRESULT_DIR=' + str(out) + '\n' +
          ('ISOLATED_INTEGRATION_CHECK_PASS' if code == 0 else 'ISOLATED_INTEGRATION_CHECK_FAIL'), flush=True)
    return code


if __name__ == '__main__':
    raise SystemExit(main())
