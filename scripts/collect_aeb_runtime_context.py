#!/usr/bin/env python3
"""Collect laptop prerequisites for a CARLA AEB trial; do not start a simulation."""
import argparse
import hashlib
from html import escape
import json
import os
from pathlib import Path
import re
import shutil
import shlex
import subprocess
import sys
import tempfile

VERIFIED_RELEASE = 'de2cf75129b841ac4340c1eb9313fa5991e78b30'
# Historical reports retain their original revision; the mapped commit has the
# identical tree (see results/closeout_20261118/commit_pin_audit.json).
LEGACY_VERIFIED_RELEASE = 'd08ad5876a8197c1c97cbf3cfcffe8e9abd20e46'


def require(value, reason):
    if not value:
        raise ValueError(reason)


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def read_json(path):
    require(path.is_file() and path.stat().st_size <= 12_000_000, 'REPORT_MISSING_OR_TOO_LARGE:' + str(path))
    return json.loads(path.read_text())


def inside(path, root):
    path = Path(path).resolve()
    require(path.is_relative_to(root.resolve()), 'REPORT_PATH_OUTSIDE_RESULT:' + str(path))
    return path


def prior_results(path):
    prior = read_json(path)
    require(prior.get('status') == 'passed' and prior.get('revision') in (VERIFIED_RELEASE, LEGACY_VERIFIED_RELEASE),
            'PREVIOUS_RELEASE_NOT_VERIFIED')
    require(prior.get('original_source_unchanged') is True and prior.get('synthetic_inputs') is True
            and prior.get('CARLA_started') is False, 'PREVIOUS_SCOPE_OR_SOURCE_CHANGED')
    workspace = Path(prior['workspace']).resolve()
    require(workspace.parent == path.resolve().parent, 'PREVIOUS_WORKSPACE_PATH_MISMATCH')
    child_path = inside(prior['check_summary'], workspace.parent/'checks')
    require(sha(child_path) == prior['check_summary_sha256'], 'PREVIOUS_CHILD_DIGEST_CHANGED')
    child = read_json(child_path)
    require(child.get('status') == 'passed' and child.get('source_unchanged') is True
            and child.get('aeb_ros_cases') == 13 and child.get('aeb_yaw_profile_ros_cases') == 9
            and child.get('presentation_ros_cases') == 4
            and child.get('presentation_pure_cases') == {'timed_yield': 14, 'range_omission': 8},
            'PREVIOUS_48_CASES_NOT_PASSED')
    stages = child.get('steps', [])
    require([s['name'] for s in stages] == ['aeb_first', 'aeb_yaw_profile', 'presentation'],
            'PREVIOUS_STAGE_ORDER_CHANGED')
    records = []
    for stage, expected in zip(stages, (13, 9, 4)):
        report_path = inside(stage['summary'], workspace.parent/'checks')
        require(sha(report_path) == stage['summary_sha256'], 'STAGE_REPORT_DIGEST_CHANGED:' + stage['name'])
        report = read_json(report_path)
        cases = report.get('cases', [])
        require(report.get('status') == 'passed' and report.get('case_count') == expected
                and len(cases) == expected and len({c['name'] for c in cases}) == expected
                and all(c.get('status') == 'passed' for c in cases), 'STAGE_CASES_CHANGED:' + stage['name'])
        records.append(dict(name=stage['name'], cases=expected, summary_sha256=sha(report_path)))
    sources = dict(child['source_sha256'], **prior['materialized_control_sha256'])
    for name, digest in sources.items():
        source = inside(workspace/name, workspace)
        require(source.is_file() and sha(source) == digest, 'VERIFIED_WORKSPACE_SOURCE_CHANGED:' + name)
    before = read_json(workspace.parent/'original_before.json')
    after = read_json(workspace.parent/'original_after.json')
    require(before == after, 'PREVIOUS_ORIGINAL_SNAPSHOT_MISMATCH')
    return prior, dict(status='verified', cases=48, stages=records, source_files_verified=len(sources),
                       top_summary_sha256=sha(path), child_summary_sha256=sha(child_path),
                       recorded_revision=prior['revision'], mapped_revision=VERIFIED_RELEASE), after


def source_snapshot(root, names):
    files = {}
    for name in names:
        require(not Path(name).is_absolute() and '..' not in Path(name).parts, 'INVALID_SOURCE_PATH')
        path = root/name
        files[name] = ({'symlink': os.readlink(path)} if path.is_symlink() else
                       {'sha256': sha(path)} if path.is_file() else {'missing': True})
    status = subprocess.check_output(['git', '-C', str(root), 'status', '--porcelain=v1', '-z',
                                     '--untracked-files=all'], env=dict(os.environ, GIT_OPTIONAL_LOCKS='0'))
    return dict(files=files, git_status_sha256=hashlib.sha256(status).hexdigest())


def hardware(out):
    memory = Path('/proc/meminfo').read_text()
    total = re.search(r'^MemTotal:\s+(\d+) kB', memory, re.M)
    info = dict(ram_gib=round(int(total[1])/1024**2, 2) if total else None,
                output_filesystem_free_gib=round(shutil.disk_usage(out).free/1024**3, 2),
                os_release=Path('/etc/os-release').read_text(), graphics_devices=[], nvidia_gpus=[])
    for executable, args, key in (
            ('lspci', [], 'graphics_devices'),
            ('nvidia-smi', ['--query-gpu=name,memory.total,driver_version', '--format=csv,noheader,nounits'], 'nvidia_gpus')):
        if not shutil.which(executable):
            continue
        try:
            process = subprocess.run([executable, *args], capture_output=True, text=True, timeout=5)
            if process.returncode == 0:
                info[key] = [line for line in process.stdout.splitlines()
                             if key == 'nvidia_gpus' or re.search('VGA|3D controller|Display controller', line, re.I)]
            else:
                info[key + '_query_failed'] = True
        except subprocess.TimeoutExpired:
            info[key + '_query_timed_out'] = True
    return info


def carla_locations(explicit):
    roots = {Path.home()/'carla', Path.home()/'CARLA_0.9.15', Path('/opt/carla')}
    if explicit:
        roots.add(explicit.expanduser())
    for parent in (Path.home(), Path.home()/'Downloads', Path('/opt')):
        if parent.is_dir():
            try:
                roots.update(p for p in parent.iterdir() if p.is_dir() and 'carla' in p.name.lower())
            except PermissionError:
                pass
    return [dict(root=str(p), server_script=(p/'CarlaUE4.sh').is_file(),
                 pythonapi=(p/'PythonAPI/carla').is_dir(),
                 sdk_distributions=[f.name for f in sorted((p/'PythonAPI/carla/dist').glob('carla*'))[:20]])
            for p in sorted(roots) if p.is_dir()]


PROBE = r'''
import importlib.metadata as metadata
import importlib.util
import json,sys
result={'python':sys.executable,'python_version':sys.version.split()[0]}
for package in ('torch','ultralytics','numpy','carla'):
    try:result[package+'_version']=metadata.version(package)
    except metadata.PackageNotFoundError:result[package+'_version']=None
try:
    import torch
    result['torch_cuda_available']=torch.cuda.is_available()
    result['torch_cuda_build']=torch.version.cuda
except Exception as error:result['torch_probe_error']=type(error).__name__+': '+str(error)
for path in json.loads(sys.argv[1]):sys.path.insert(0,path)
try:result['carla_module_found']=importlib.util.find_spec('carla') is not None
except (ImportError,ValueError):result['carla_module_found']=False
if result['carla_module_found']:
    try:
        import carla
        result['carla_module_path']=carla.__file__
        client=carla.Client('127.0.0.1',2000)
        client.set_timeout(2.0)
        result['carla_client_version']=client.get_client_version()
        try:result['carla_server_version']=client.get_server_version()
        except Exception:result['carla_server_version']=None
    except Exception as error:result['carla_probe_error']=type(error).__name__+': '+str(error)
try:
    from pp_msgs.msg import Object
    result['compiled_Object_fields']=dict(Object.get_fields_and_field_types())
except Exception as error:result['ros_message_probe_error']=type(error).__name__+': '+str(error)
print(json.dumps(result,allow_nan=False))
'''


def collect(args, out, result):
    prior, verification, previous_snapshot = prior_results(args.prior_summary)
    source = Path(prior['source_repository']).resolve()
    require(not out.is_relative_to(source) and not out.is_relative_to(Path(prior['workspace']).resolve()),
            'OUTPUT_MUST_BE_OUTSIDE_SOURCE_WORKSPACES')
    result['previous_verification'] = verification
    overlay = source/'install/setup.bash'
    require(overlay.is_file() and str(overlay) == prior.get('original_overlay')
            and sha(overlay) == prior['original_overlay_setup_sha256'], 'EXISTING_ROS_OVERLAY_CHANGED')
    before = source_snapshot(source, previous_snapshot['files'])
    try:
        result['hardware'] = hardware(out)
        locations = carla_locations(args.carla_root)
        result['carla_common_locations_found'] = locations
        result['carla_search_is_exhaustive'] = False
        api = [str(Path(p['root'])/'PythonAPI/carla') for p in locations if p['pythonapi']]
        model = Path.home()/'pp_models/carla_c3_v1.pt'
        result['c3_model'] = dict(path=str(model), exists=model.is_file(), sha256=sha(model) if model.is_file() else None)
        python = args.python.expanduser().absolute()
        if not python.is_file():
            result['runtime_probe'] = dict(status='unavailable', reason='PYTHON_NOT_FOUND', path=str(python))
        else:
            probe = out/'probe.py'
            probe.write_text(PROBE)
            runner = out/'probe.sh'
            runner.write_text('set -e\nsource /opt/ros/humble/setup.bash\nsource ' + shlex.quote(str(overlay)) +
                              '\nexec ' + shlex.join([str(python), str(probe), json.dumps(api)]) + '\n')
            env = dict(os.environ, PYTHONDONTWRITEBYTECODE='1')
            try:
                process = subprocess.run(['bash', str(runner)], env=env, capture_output=True, text=True, timeout=30)
                (out/'probe.log').write_text(process.stdout + process.stderr)
                require(process.returncode == 0, 'PROBE_PROCESS_FAILED:see probe.log')
                result['runtime_probe'] = dict(status='collected', **json.loads(process.stdout.splitlines()[-1]))
            except (ValueError, subprocess.TimeoutExpired) as error:
                result['runtime_probe'] = dict(status='error', reason=str(error))
        result['next_action'] = 'Review CARLA installation, graphics and Python compatibility before preparing a live workspace'
    finally:
        after = source_snapshot(source, previous_snapshot['files'])
        result['original_source_unchanged'] = before == after
        require(before == after, 'ORIGINAL_SOURCE_CHANGED_DURING_COLLECTION')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--prior-summary', type=Path, required=True)
    parser.add_argument('--python', type=Path, default=Path.home()/'pp_venvs/detector_cpu/bin/python')
    parser.add_argument('--carla-root', type=Path)
    parser.add_argument('--output-root', type=Path, default=Path.home()/'pp_notes/aeb_runtime_context')
    args = parser.parse_args()
    args.prior_summary = args.prior_summary.expanduser().resolve()
    args.output_root = args.output_root.expanduser().resolve()
    # Validate the output location before creating a directory in a source workspace.
    prior = read_json(args.prior_summary)
    require(not args.output_root.is_relative_to(Path(prior['source_repository']).resolve())
            and not args.output_root.is_relative_to(Path(prior['workspace']).resolve()),
            'OUTPUT_MUST_BE_OUTSIDE_SOURCE_WORKSPACES')
    args.output_root.mkdir(parents=True, exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix='context_', dir=args.output_root))
    result = dict(status='error', collector_sha256=sha(__file__), CARLA_started=False,
                  ROS_nodes_started=False, C3_inference_run=False, software_installed=False,
                  scope='Read-only laptop installation context, not live-trial readiness or performance')
    try:
        collect(args, out, result)
        result['status'] = 'collected'
        code = 0
    except Exception as error:
        result['error'] = str(error)
        code = 1
    (out/'summary.json').write_text(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False) + '\n')
    page = '<meta charset="utf-8"><h1>AEB 실제 실행 준비 환경 수집</h1><p>설치 위치·GPU·여유 공간·SDK를 확인하며 시뮬레이션은 시작하지 않습니다.</p><pre>'
    (out/'index.html').write_text(page + escape(json.dumps(result, ensure_ascii=False, indent=2)) + '</pre>')
    print('REPORT_HTML=' + str(out/'index.html') + '\nRESULT_DIR=' + str(out) + '\n' +
          ('AEB_RUNTIME_CONTEXT_COMPLETE' if code == 0 else 'AEB_RUNTIME_CONTEXT_FAIL'), flush=True)
    return code


if __name__ == '__main__':
    raise SystemExit(main())
