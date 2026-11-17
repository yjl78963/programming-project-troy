#!/usr/bin/env python3
"""Create a separate CUDA/C3/CARLA-client environment; preserve the CPU environment."""
import argparse
import hashlib
from html import escape
import importlib.util
import json
import os
from pathlib import Path
import re
import shlex
import shutil
import subprocess
import sys
import tempfile

COLLECTOR_REVISION = '2aa8cb2ccea5c7262b858ae0df4fb4625761e6c5'
COLLECTOR_SHA256 = 'bfae97678512e8b2e7a7d57e20929f508250bc6f6630f98ee98bcd16282ba827'
MODEL_SHA256 = 'ef2e6fe4712e7d8cf3b3f1d1a02fc4f1e477845d972452670aecbb89aed98c41'
TORCH = 'https://download-r2.pytorch.org/whl/cu121/torch-2.5.1%2Bcu121-cp310-cp310-linux_x86_64.whl#sha256=92af92c569de5da937dd1afb45ecfdd598ec1254cf2e49e3d698cb24d71aae14'
VISION = 'https://download-r2.pytorch.org/whl/cu121/torchvision-0.20.1%2Bcu121-cp310-cp310-linux_x86_64.whl#sha256=304937b82c933d5155bd04d771f4b187273f67a76050bb4276b521f7e9b4c4e7'
CARLA = 'https://files.pythonhosted.org/packages/86/5a/74cf6657e5bb4b8ffe790ef92a01d7f44592a992d758c7053cd6bc75bd96/carla-0.9.15-cp310-cp310-manylinux_2_27_x86_64.whl#sha256=61449e33260f6a0cfd2f88d56f2463a5797a0b51bc46618beec07365422d4ad6'
VERSIONS = {'torch': '2.5.1+cu121', 'torchvision': '0.20.1+cu121', 'ultralytics': '8.3.228',
            'numpy': '1.26.4', 'opencv-python': '4.10.0.84', 'carla': '0.9.15'}


def require(value, reason):
    if not value:
        raise ValueError(reason)


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def locate(root, pattern, digest, workspace_report=False):
    require(re.fullmatch('[0-9a-f]{64}', digest), 'INVALID_REPORT_DIGEST')
    found = sorted({p.resolve() for p in root.glob(pattern) if p.is_file() and sha(p) == digest})
    if workspace_report:
        found = [p for p in found if Path(json.loads(p.read_text())['workspace']).resolve().parent == p.parent]
    require(found, 'REPORT_DIGEST_NOT_FOUND:' + str(root))
    return found[0]


def driver_gate():
    tool = shutil.which('nvidia-smi')
    require(tool, 'NVIDIA_SMI_MISSING:GPU installation has not started')
    process = subprocess.run([tool, '--query-gpu=name,memory.total,driver_version',
                              '--format=csv,noheader,nounits'], capture_output=True, text=True, timeout=10)
    require(process.returncode == 0 and process.stdout.strip(), 'NVIDIA_DRIVER_QUERY_FAILED')
    rows = [row.strip() for row in process.stdout.splitlines() if row.strip()]
    for row in rows:
        parts = [p.strip() for p in row.split(',')]
        require(len(parts) == 3, 'INVALID_GPU_DRIVER_REPORT')
        version = tuple(int(v) for v in parts[2].split('.'))
        require(version >= (525, 60, 13), 'CUDA_12_1_DRIVER_TOO_OLD')
    return rows


def outside_cpu_environment(venv_root, output_root, cpu_python):
    cpu_prefix = Path(cpu_python).expanduser().absolute().parent.parent.resolve()
    require(not venv_root.is_relative_to(cpu_prefix) and not output_root.is_relative_to(cpu_prefix),
            'NEW_DIRECTORIES_MUST_BE_OUTSIDE_CPU_ENVIRONMENT')


def cpu_inventory(python):
    code = ('import importlib.metadata as m,json,sys; print(json.dumps(dict(python=sys.executable,'
            'packages=sorted((d.metadata.get("Name", ""),d.version) for d in m.distributions()))))')
    process = subprocess.run([str(python), '-c', code], capture_output=True, text=True, timeout=20,
                             env=dict(os.environ, PYTHONDONTWRITEBYTECODE='1', PYTHONNOUSERSITE='1'))
    require(process.returncode == 0, 'CPU_ENVIRONMENT_METADATA_UNAVAILABLE')
    return json.loads(process.stdout)


def command(args, log, cwd, environment):
    print('AEB_GPU_LOG=' + str(log), flush=True)
    with log.open('w') as stream:
        process = subprocess.run(args, cwd=cwd, env=environment, stdout=stream, stderr=subprocess.STDOUT)
    require(process.returncode == 0, 'COMMAND_FAILED:see ' + str(log))


SMOKE = r'''
from pathlib import Path
import hashlib,importlib.metadata as metadata,json,sys,time
import numpy as np
import torch,torchvision
expected=json.loads(sys.argv[3])
for name,version in expected.items():
    assert metadata.version(name)==version, 'PACKAGE_VERSION_MISMATCH:'+name
assert torch.cuda.is_available(), 'CUDA_UNAVAILABLE_IN_NEW_ENV'
assert torch.version.cuda=='12.1', 'CUDA_BUILD_MISMATCH'
assert Path(torch.__file__).resolve().is_relative_to(Path(sys.prefix).resolve()), 'TORCH_OUTSIDE_NEW_VENV'
assert Path(torchvision.__file__).resolve().is_relative_to(Path(sys.prefix).resolve()), 'VISION_OUTSIDE_NEW_VENV'
assert torch.arange(16,device='cuda:0').sum().item()==120
boxes=torch.tensor([[0.,0.,10.,10.],[1.,1.,9.,9.]],device='cuda:0')
scores=torch.tensor([.9,.8],device='cuda:0')
assert torchvision.ops.nms(boxes,scores,.5).tolist()==[0], 'CUDA_NMS_FAILED'
from cv_bridge import CvBridge
image=CvBridge().cv2_to_imgmsg(np.zeros((4,4,3),dtype=np.uint8),encoding='bgr8')
assert image.width==image.height==4
from pp_msgs.msg import Object
assert dict(Object.get_fields_and_field_types())==json.loads(sys.argv[4]), 'ROS_OBJECT_SCHEMA_CHANGED'
import carla
client_version=carla.Client('127.0.0.1',2000).get_client_version()
assert client_version.startswith('0.9.15'), 'CARLA_CLIENT_VERSION_MISMATCH'
model_path=Path(sys.argv[1])
assert hashlib.sha256(model_path.read_bytes()).hexdigest()==sys.argv[2], 'C3_MODEL_CHANGED'
from ultralytics import YOLO
model=YOLO(str(model_path))
ids=[i for i,name in model.names.items() if name=='person']
assert ids, 'C3_PERSON_CLASS_MISSING'
torch.cuda.reset_peak_memory_stats()
started=time.perf_counter()
predictions=model.predict(np.zeros((720,1280,3),dtype=np.uint8),imgsz=1280,device='cuda:0',
                          half=False,conf=.7,classes=ids,verbose=False,save=False)
torch.cuda.synchronize()
assert len(predictions)==1 and predictions[0].boxes.data.is_cuda, 'C3_NOT_ON_CUDA'
info=dict(status='passed',python=sys.executable,versions={n:metadata.version(n) for n in expected},
          GPU=torch.cuda.get_device_name(0),compute_capability=list(torch.cuda.get_device_capability(0)),
          cuda_build=torch.version.cuda,half=False,image_size=[1280,720],input='synthetic black image',
          cuda_tensor_and_nms_passed=True,ROS_cv_bridge_passed=True,ROS_Object_schema_unchanged=True,
          CARLA_client_version=client_version,model_sha256=sys.argv[2],
          model_warmup_ms=(time.perf_counter()-started)*1000,
          peak_reserved_MiB=torch.cuda.max_memory_reserved()/1024**2,
          free_gpu_MiB_after_warmup=torch.cuda.mem_get_info()[0]/1024**2,
          accuracy_evaluated=False,whole_pipeline_20hz_validated=False,CARLA_server_started=False)
Path(sys.argv[5]).write_text(json.dumps(info,indent=2)+'\n')
'''


def prepare(args, out, result):
    context_path = locate(args.context_root, 'context_*/summary.json', args.context_sha256)
    context = json.loads(context_path.read_text())
    require(context.get('status') == 'collected' and context.get('collector_sha256') == COLLECTOR_SHA256
            and context.get('original_source_unchanged') is True, 'CONTEXT_NOT_VERIFIED')
    outside_cpu_environment(args.venv_root, out, context['runtime_probe']['python'])
    previous = context['previous_verification']
    require(previous.get('status') == 'verified' and previous.get('cases') == 48, 'PRIOR_48_CASES_NOT_VERIFIED')
    prior_path = locate(Path.home()/'pp_notes/isolated_integration', 'isolated_*/summary.json',
                        previous['top_summary_sha256'], workspace_report=True)
    prior = json.loads(prior_path.read_text())
    source = Path(prior['source_repository']).resolve()
    require(not out.is_relative_to(source) and not args.venv_root.is_relative_to(source),
            'NEW_ENVIRONMENT_MUST_BE_OUTSIDE_SOURCE_REPOSITORY')
    data = subprocess.check_output(['git', '-C', str(source), 'show',
                                    COLLECTOR_REVISION + ':scripts/collect_aeb_runtime_context.py'])
    require(hashlib.sha256(data).hexdigest() == COLLECTOR_SHA256, 'COLLECTOR_REFERENCE_CHANGED')
    reference = out/'collector_reference.py'
    reference.write_bytes(data)
    spec = importlib.util.spec_from_file_location('verified_collector', reference)
    helper = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(helper)
    _, verification, original_snapshot = helper.prior_results(prior_path)
    require(verification['top_summary_sha256'] == previous['top_summary_sha256'], 'PRIOR_REPORT_MISMATCH')
    overlay = source/'install/setup.bash'
    require(sha(overlay) == prior['original_overlay_setup_sha256'], 'ORIGINAL_ROS_OVERLAY_CHANGED')
    model = Path(context['c3_model']['path'])
    require(context['c3_model'].get('sha256') == MODEL_SHA256 and model.is_file()
            and sha(model) == MODEL_SHA256, 'REVIEWED_C3_MODEL_MISSING_OR_CHANGED')
    result['nvidia_gpus'] = driver_gate()
    require(shutil.disk_usage(out).free >= 15*1024**3, 'NEED_15_GIB_FREE_FOR_NEW_ENVIRONMENT')
    system_python = Path('/usr/bin/python3')
    version = subprocess.check_output([str(system_python), '-c',
        'import sys,platform,venv,ensurepip; print(platform.machine(),sys.version_info.major,sys.version_info.minor)'],
        text=True).strip()
    require(version == 'x86_64 3 10', 'UBUNTU_PYTHON_3_10_X86_64_REQUIRED')
    cpu = Path(context['runtime_probe']['python'])
    cpu_before = cpu_inventory(cpu)
    source_before = helper.source_snapshot(source, original_snapshot['files'])
    result.update(context_summary_sha256=sha(context_path),prior_cases_verified=48,model_sha256=MODEL_SHA256,
                  cpu_python=str(cpu),package_versions=VERSIONS,original_ROS_overlay=str(overlay))
    try:
        args.venv_root.mkdir(parents=True, exist_ok=True)
        venv = Path(tempfile.mkdtemp(prefix='detector_gpu_aeb_', dir=args.venv_root))
        python = venv/'bin/python'
        result.update(gpu_venv=str(venv),gpu_python=str(python),phase='create_venv')
        print('AEB_GPU_VENV=' + str(venv), flush=True)
        env = dict(os.environ, PYTHONDONTWRITEBYTECODE='1', PYTHONNOUSERSITE='1', PYTHONPATH='',
                   PIP_CONFIG_FILE=os.devnull, PIP_EXTRA_INDEX_URL='', PIP_DISABLE_PIP_VERSION_CHECK='1')
        for key, directory in (('TMPDIR','tmp'),('YOLO_CONFIG_DIR','ultralytics'),('MPLCONFIGDIR','matplotlib'),
                               ('TORCH_HOME','torch_cache'),('CUDA_CACHE_PATH','cuda_cache')):
            folder=out/directory;folder.mkdir();env[key]=str(folder)
        command([str(system_python), '-m', 'venv', '--system-site-packages', str(venv)],
                out/'venv.log', out, env)
        result['phase'] = 'install_pip'
        print('AEB_GPU_STAGE=install_pip', flush=True)
        command([str(python), '-m', 'pip', 'install', '--no-cache-dir', '--index-url',
                 'https://pypi.org/simple', 'pip==25.3'], out/'pip_bootstrap.log', out, env)
        constraints = out/'constraints.txt'
        constraints.write_text(''.join(name+'=='+version+'\n' for name, version in VERSIONS.items()))
        result['phase'] = 'install_packages'
        print('AEB_GPU_STAGE=install_packages', flush=True)
        command([str(python), '-m', 'pip', 'install', '--no-cache-dir', '--index-url',
                 'https://pypi.org/simple', '--constraint', str(constraints), '--report', str(out/'pip_install.json'),
                 TORCH, VISION, CARLA, 'ultralytics==8.3.228', 'numpy==1.26.4', 'opencv-python==4.10.0.84'],
                out/'packages.log', out, env)
        result['phase'] = 'CUDA_C3_and_CARLA_client_smoke'
        print('AEB_GPU_STAGE=CUDA_C3_and_CARLA_client_smoke', flush=True)
        smoke = out/'smoke.py';smoke.write_text(SMOKE)
        smoke_report = out/'gpu_smoke.json'
        runner = out/'smoke.sh'
        runner.write_text('set -e\nsource /opt/ros/humble/setup.bash\nsource '+shlex.quote(str(overlay))+
                          '\nexec '+shlex.join([str(python),str(smoke),str(model),MODEL_SHA256,
                          json.dumps(VERSIONS),json.dumps(context['runtime_probe']['compiled_Object_fields']),
                          str(smoke_report)])+'\n')
        command(['bash',str(runner)],out/'smoke.log',out,env)
        result['gpu_smoke'] = json.loads(smoke_report.read_text())
        require(result['gpu_smoke'].get('status') == 'passed', 'GPU_SMOKE_NOT_PASSED')
        result['phase'] = 'complete'
    finally:
        result['CPU_environment_unchanged'] = cpu_inventory(cpu) == cpu_before
        result['original_source_unchanged'] = helper.source_snapshot(source, original_snapshot['files']) == source_before
        result['original_ROS_overlay_unchanged'] = sha(overlay) == prior['original_overlay_setup_sha256']
        require(result['CPU_environment_unchanged'] and result['original_source_unchanged']
                and result['original_ROS_overlay_unchanged'], 'EXISTING_ENVIRONMENT_OR_SOURCE_CHANGED')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--context-sha256', required=True)
    parser.add_argument('--context-root', type=Path, default=Path.home()/'pp_notes/aeb_runtime_context')
    parser.add_argument('--venv-root', type=Path, default=Path.home()/'pp_venvs')
    parser.add_argument('--output-root', type=Path, default=Path.home()/'pp_notes/aeb_gpu_prepare')
    args = parser.parse_args()
    args.context_root = args.context_root.expanduser().resolve()
    args.venv_root = args.venv_root.expanduser().resolve()
    args.output_root = args.output_root.expanduser().resolve()
    repo = Path(subprocess.check_output(['git','rev-parse','--show-toplevel'],text=True).strip()).resolve()
    require(not args.output_root.is_relative_to(repo) and not args.venv_root.is_relative_to(repo),
            'OUTPUT_AND_NEW_VENV_MUST_BE_OUTSIDE_REPOSITORY')
    context_path = locate(args.context_root, 'context_*/summary.json', args.context_sha256)
    context = json.loads(context_path.read_text())
    outside_cpu_environment(args.venv_root, args.output_root, context['runtime_probe']['python'])
    args.output_root.mkdir(parents=True,exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix='gpu_',dir=args.output_root))
    result = dict(status='error',preparer_sha256=sha(__file__),CARLA_server_started=False,ROS_nodes_started=False,
                  whole_pipeline_ready=False,simultaneous_CARLA_C3_GPU_memory_validated=False,
                  scope='Separate CUDA environment plus C3 synthetic warmup and CARLA client only')
    try:
        prepare(args,out,result)
        result['status']='passed';code=0
    except Exception as error:
        result['error']=str(error);code=1
    (out/'summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    page='<meta charset="utf-8"><h1>AEB 별도 GPU 환경 준비</h1><p>CUDA·C3 웜업·CARLA 클라이언트를 확인합니다. 서버/전체 폐루프는 별도 단계입니다.</p><pre>'
    (out/'index.html').write_text(page+escape(json.dumps(result,ensure_ascii=False,indent=2))+'</pre>')
    print('REPORT_HTML='+str(out/'index.html')+'\nRESULT_DIR='+str(out)+'\n'+
          ('AEB_GPU_ENV_READY' if code==0 else 'AEB_GPU_ENV_FAIL'),flush=True)
    return code


if __name__=='__main__':
    raise SystemExit(main())
