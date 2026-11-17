#!/usr/bin/env python3
"""Install an owned CARLA 0.9.15 server and smoke-test it with the verified C3 GPU env."""
import argparse
import ctypes.util
import fcntl
import gzip
import hashlib
from html import escape
import importlib.util
import json
import os
from pathlib import Path, PurePosixPath
import re
import shlex
import shutil
import signal
import socket
import subprocess
import tempfile
import time
import urllib.parse
import urllib.request
import xml.etree.ElementTree as ET

URL = 'https://downloads.carlasim.com/Linux/CARLA_0.9.15.tar.gz'
RELEASE = 'https://github.com/carla-simulator/carla/releases/tag/0.9.15'
GPU_REVISION = 'fb0bead05a1a281fc7f7ad9506590fed4c7360c5'
GPU_SHA = '43659de777ba38b58057bae2b659a7686eb2a3266559b2384d8055ebe23e9811'
KIND = 'managed_carla_0_9_15_v1'
GIB = 1024**3
SERVER_ARGS = ['/Game/Carla/Maps/Town02', '-quality-level=Low', '-RenderOffScreen',
               '-nosound', '-ResX=640', '-ResY=360', '-benchmark', '-fps=20', '-carla-rpc-port=2000']


def require(value, reason):
    if not value:
        raise ValueError(reason)


def checksum(path):
    digest = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for chunk in iter(lambda: stream.read(8*1024**2), b''):
            digest.update(chunk)
    return digest.hexdigest()


def write_json(path, data):
    with tempfile.NamedTemporaryFile(mode='w', dir=path.parent, delete=False) as stream:
        json.dump(data, stream, ensure_ascii=False, indent=2)
        stream.write('\n')
        temporary = stream.name
    os.replace(temporary, path)


def load_reference(repo, revision, name, digest, out):
    data = subprocess.check_output(['git','-C',str(repo),'show',revision+':scripts/'+name])
    require(hashlib.sha256(data).hexdigest() == digest, 'REFERENCE_CHANGED:' + name)
    path = out/name
    path.write_bytes(data)
    spec = importlib.util.spec_from_file_location(name[:-3], path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class HTTPSRedirect(urllib.request.HTTPRedirectHandler):
    def __init__(self, hosts):
        self.hosts = hosts

    def redirect_request(self, request, fp, code, message, headers, newurl):
        parsed = urllib.parse.urlsplit(newurl)
        require(parsed.scheme == 'https', 'NON_HTTPS_DOWNLOAD_REDIRECT')
        self.hosts.add(parsed.hostname)
        return super().redirect_request(request, fp, code, message, headers, newurl)


def download(cache, result, open_url=None):
    cache.mkdir(parents=True, exist_ok=True)
    archive = cache/'CARLA_0.9.15.tar.gz'
    partial = cache/'CARLA_0.9.15.tar.gz.part'
    record = cache/'download.json'
    if record.is_file():
        state = json.loads(record.read_text())
        require(state.get('kind') == KIND and state.get('source_url') == URL, 'UNRECOGNIZED_DOWNLOAD_CACHE')
    else:
        require(not archive.exists() and not partial.exists(), 'CACHE_FILE_HAS_NO_PROVENANCE')
        state = dict(kind=KIND, source_url=URL, complete=False)
        write_json(record,state)
    if state.get('complete') and archive.is_file():
        print('CARLA_STAGE=verify_cached_archive',flush=True)
        require(checksum(archive) == state.get('sha256'), 'CACHED_ARCHIVE_CHANGED')
        result.update(download_reused=True, archive_sha256=state['sha256'], archive_size_bytes=archive.stat().st_size)
        return archive
    # A connection can fail after the final byte, or the process can stop between
    # the archive rename and metadata write. Recover those owned cache states.
    recovered = archive if archive.is_file() else (
        partial if partial.is_file() and state.get('total') == partial.stat().st_size else None)
    if recovered is not None:
        state.update(complete=True,sha256=checksum(recovered),size_bytes=recovered.stat().st_size)
        if recovered == partial:
            os.replace(partial,archive)
        write_json(record,state)
        result.update(download_reused=True,archive_sha256=state['sha256'],archive_size_bytes=state['size_bytes'])
        return archive
    hosts = {urllib.parse.urlsplit(URL).hostname}
    if open_url is None:
        open_url = urllib.request.build_opener(HTTPSRedirect(hosts)).open
    offset = partial.stat().st_size if partial.is_file() else 0
    headers = {'Accept-Encoding':'identity'}
    if offset:
        headers['Range'] = 'bytes='+str(offset)+'-'
        validator = state.get('etag') or state.get('last_modified')
        if validator:
            headers['If-Range'] = validator
    result['download_hosts'] = sorted(hosts)
    try:
        with open_url(urllib.request.Request(URL,headers=headers),timeout=60) as response:
            status = response.status
            total = None
            if status == 206:
                match = re.fullmatch(r'bytes (\d+)-(\d+)/(\d+)',response.headers.get('Content-Range',''))
                require(match and int(match[1]) == offset, 'INVALID_DOWNLOAD_RANGE')
                total = int(match[3])
                require(not state.get('total') or total == state['total'], 'ARCHIVE_CHANGED_DURING_RESUME')
            else:
                require(status == 200, 'UNEXPECTED_DOWNLOAD_STATUS:'+str(status))
                offset = 0
                if response.headers.get('Content-Length'):
                    total = int(response.headers['Content-Length'])
            remaining = max(0,total-offset) if total is not None else 25*GIB
            require(shutil.disk_usage(cache).free >= remaining+40*GIB, 'NOT_ENOUGH_SPACE_FOR_DOWNLOAD_AND_EXTRACTION')
            state.update(complete=False,total=total,etag=response.headers.get('ETag'),
                         last_modified=response.headers.get('Last-Modified'))
            write_json(record,state)
            result['download_resumed_from_bytes'] = offset
            count = offset
            last = 0.
            with partial.open('ab' if offset else 'wb') as stream:
                while True:
                    chunk = response.read(8*1024**2)
                    if not chunk:
                        break
                    if count == 0:
                        require(chunk[:2] == b'\x1f\x8b', 'DOWNLOAD_IS_NOT_GZIP')
                    stream.write(chunk)
                    count += len(chunk)
                    if time.monotonic()-last >= 5:
                        print('CARLA_DOWNLOAD_MIB='+str(count//1024**2)+('/'+str(total//1024**2) if total else ''),flush=True)
                        last = time.monotonic()
            require(total is None or count == total, 'DOWNLOAD_INCOMPLETE:rerun to resume')
        require(partial.stat().st_size > 0, 'EMPTY_DOWNLOAD')
        print('CARLA_STAGE=hash_download',flush=True)
        state.update(complete=True,sha256=checksum(partial),size_bytes=partial.stat().st_size)
        os.replace(partial,archive)
        write_json(record,state)
        result.update(archive_sha256=state['sha256'],archive_size_bytes=state['size_bytes'],download_reused=False)
        return archive
    finally:
        result['download_hosts'] = sorted(hosts)


def extract_archive(archive, target):
    import tarfile
    base = target.resolve()
    seen = set()
    total = 0
    count = 0
    last = 0.
    with gzip.open(archive,'rb') as compressed, tarfile.open(fileobj=compressed,mode='r|') as tar:
        for member in tar:
            name = PurePosixPath(member.name)
            require(not name.is_absolute() and '..' not in name.parts, 'UNSAFE_ARCHIVE_PATH:'+member.name)
            if str(name) == '.':
                continue
            path = target/str(name)
            require(path.resolve().is_relative_to(base), 'ARCHIVE_PATH_ESCAPES_INSTALLATION')
            require(str(name) not in seen or member.isdir(), 'DUPLICATE_ARCHIVE_MEMBER:'+str(name))
            seen.add(str(name));count += 1
            require(count <= 300000, 'ARCHIVE_MEMBER_LIMIT_EXCEEDED')
            path.parent.mkdir(parents=True,exist_ok=True)
            if member.isdir():
                path.mkdir(exist_ok=True)
            elif member.isfile():
                require(0 <= member.size <= 100*GIB and total+member.size <= 100*GIB, 'ARCHIVE_SIZE_LIMIT_EXCEEDED')
                require(shutil.disk_usage(target).free >= member.size+5*GIB, 'NOT_ENOUGH_SPACE_TO_EXTRACT:'+str(name))
                source = tar.extractfile(member)
                written = 0
                with source, path.open('xb') as stream:
                    while True:
                        chunk = source.read(8*1024**2)
                        if not chunk:
                            break
                        stream.write(chunk);written += len(chunk);total += len(chunk)
                        if time.monotonic()-last >= 5:
                            print('CARLA_EXTRACTED_MIB='+str(total//1024**2),flush=True);last=time.monotonic()
                require(written == member.size, 'ARCHIVE_MEMBER_TRUNCATED')
                path.chmod(member.mode & 0o777)
            elif member.issym() or member.islnk():
                link = PurePosixPath(member.linkname)
                require(not link.is_absolute(), 'ABSOLUTE_ARCHIVE_LINK')
                linked = (path.parent/str(link)) if member.issym() else (target/str(link))
                require(linked.resolve().is_relative_to(base), 'ARCHIVE_LINK_ESCAPES_INSTALLATION')
                if member.issym():
                    path.symlink_to(str(link))
                else:
                    require(linked.is_file(), 'ARCHIVE_HARDLINK_TARGET_MISSING')
                    os.link(linked,path)
            else:
                raise ValueError('UNSUPPORTED_ARCHIVE_MEMBER:'+str(name))
        # Drain the gzip stream so its trailer/CRC is validated before any executable runs.
        while compressed.read(8*1024**2):
            require(compressed.tell() <= 110*GIB, 'ARCHIVE_EXPANSION_LIMIT_EXCEEDED')
    return dict(member_count=count,unpacked_bytes=total,gzip_crc_checked=True)


def installation(parent, archive, archive_sha):
    parent.mkdir(parents=True,exist_ok=True)
    target = parent/'CARLA_0.9.15'
    require(not target.is_symlink(), 'INSTALLATION_TARGET_IS_SYMLINK')
    marker = target/'installation.json'
    if target.exists():
        require(marker.is_file(), 'EXISTING_INSTALLATION_HAS_NO_PROVENANCE')
        saved = json.loads(marker.read_text())
        require(saved.get('kind') == KIND and saved.get('archive_sha256') == archive_sha,
                'EXISTING_INSTALLATION_PROVENANCE_CHANGED')
        if saved.get('complete'):
            for name,digest in saved['critical_sha256'].items():
                path = target/name
                require(path.resolve().is_relative_to(target.resolve()) and checksum(path) == digest,
                        'INSTALLED_CRITICAL_FILE_CHANGED:'+name)
            root=(target/saved['server_root_relative']).resolve()
            require(root.is_relative_to(target.resolve()),'INSTALLED_SERVER_ROOT_ESCAPES_INSTALLATION')
            return root,dict(saved,reused=True)
    else:
        target.mkdir()
    write_json(marker,dict(kind=KIND,archive_sha256=archive_sha,complete=False))
    attempt = Path(tempfile.mkdtemp(prefix='package_',dir=target))
    details = extract_archive(archive,attempt)
    launchers = [p for pattern in ('CarlaUE4.sh','*/CarlaUE4.sh') for p in attempt.glob(pattern) if p.is_file()]
    require(len(launchers) == 1, 'CARLA_LAUNCHER_MISSING_OR_AMBIGUOUS')
    root = launchers[0].parent
    files = [root/'CarlaUE4.sh',root/'CarlaUE4/Binaries/Linux/CarlaUE4-Linux-Shipping',
             root/'PythonAPI/carla/agents/navigation/local_planner.py']
    require(all(p.is_file() and p.resolve().is_relative_to(attempt.resolve()) for p in files),
            'CARLA_SERVER_OR_AGENTS_FILES_MISSING')
    for path in files[:2]:
        path.chmod(path.stat().st_mode & 0o777 | 0o100)
    saved = dict(kind=KIND,complete=True,archive_sha256=archive_sha,source_release=RELEASE,
                 server_root_relative=str(root.relative_to(target)),
                 critical_sha256={str(p.relative_to(target)):checksum(p) for p in files},**details)
    write_json(marker,saved)
    return root,dict(saved,reused=False)


def ports_free():
    held = []
    try:
        for port in (2000,2001,2002):
            connection = socket.socket()
            held.append(connection)
            try:
                connection.bind(('127.0.0.1',port))
            except OSError as error:
                raise ValueError('PORT_ALREADY_IN_USE:'+str(port)+':existing processes are preserved') from error
    finally:
        for connection in held:
            connection.close()


def runtime_libraries(install_missing,log):
    packages=[package for library,package in (('omp','libomp5'),('vulkan','libvulkan1'))
              if ctypes.util.find_library(library) is None]
    if not packages:
        return []
    require(install_missing,'MISSING_RUNTIME_LIBRARIES:'+','.join(packages)+':use --install-runtime-libs')
    require(shutil.which('sudo') and shutil.which('apt-get'),'APT_OR_SUDO_UNAVAILABLE')
    print('CARLA_RUNTIME_PACKAGES='+','.join(packages),flush=True)
    print('CARLA_RUNTIME_LOG='+str(log),flush=True)
    with log.open('w') as stream:
        for command in (['sudo','apt-get','update'],
                        ['sudo','apt-get','install','-y','--no-install-recommends',*packages]):
            process=subprocess.run(command,stdout=stream,stderr=subprocess.STDOUT)
            require(process.returncode==0,'RUNTIME_LIBRARY_INSTALL_FAILED:see runtime_libraries.log')
    require(all(ctypes.util.find_library(library) is not None for library in ('omp','vulkan')),
            'RUNTIME_LIBRARY_STILL_MISSING')
    return packages


PROBE = r'''
import carla,json,sys
c=carla.Client('127.0.0.1',2000);c.set_timeout(1.0)
server=c.get_server_version()
assert server.startswith('0.9.15'), 'CARLA_SERVER_VERSION_MISMATCH'
name=c.get_world().get_map().name
assert name.rsplit('/',1)[-1]=='Town02', 'UNEXPECTED_SMOKE_MAP'
print(json.dumps(dict(server_version=server,client_version=c.get_client_version(),map=name)))
'''


def wait_server(process, python, probe, log, timeout=240):
    deadline = time.monotonic()+timeout
    last = 0.
    while time.monotonic()<deadline:
        require(process.poll() is None, 'CARLA_EXITED_DURING_STARTUP:see carla_server.log')
        with log.open('w') as stream:
            try:
                check = subprocess.run([str(python),str(probe)],stdout=stream,stderr=subprocess.STDOUT,timeout=8)
            except subprocess.TimeoutExpired:
                check = None
        if check is not None and check.returncode == 0:
            return json.loads(log.read_text().splitlines()[-1])
        if time.monotonic()-last >= 10:
            print('CARLA_STARTUP=waiting_for_local_server',flush=True);last=time.monotonic()
        time.sleep(2)
    raise ValueError('CARLA_STARTUP_TIMEOUT:see carla_server.log and server_probe.log')


def stop_owned(process):
    if process.poll() is None:
        try:
            os.killpg(process.pid,signal.SIGTERM)
            process.wait(timeout=15)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid,signal.SIGKILL)
            process.wait(timeout=10)
        except ProcessLookupError:
            process.wait(timeout=10)
    return process.poll() is not None


def renderer_on_nvidia(process):
    check=subprocess.run(['nvidia-smi','-q','-x'],capture_output=True,text=True,timeout=10)
    require(check.returncode==0,'NVIDIA_RENDERER_QUERY_FAILED')
    matches=[]
    for gpu in ET.fromstring(check.stdout).findall('gpu'):
        for item in gpu.findall('./processes/process_info'):
            try:
                pid=int(item.findtext('pid','0'))
                if os.getpgid(pid)!=process.pid:
                    continue
            except (ValueError,ProcessLookupError,PermissionError):
                continue
            matches.append(dict(GPU=gpu.findtext('product_name'),pid=pid,
                                process_type=item.findtext('type'),used_memory=item.findtext('used_memory')))
    require(matches,'CARLA_NVIDIA_RENDERER_NOT_CONFIRMED')
    return matches


def prepare(args,out,result,repo,gpu_report):
    require(os.geteuid()!=0, 'RUN_CARLA_AS_NORMAL_USER_WITHOUT_SUDO')
    G = load_reference(repo,GPU_REVISION,'prepare_aeb_gpu_environment.py',GPU_SHA,out)
    require(gpu_report.get('status') == 'passed' and gpu_report.get('preparer_sha256') == GPU_SHA
            and gpu_report.get('phase') == 'complete', 'GPU_ENVIRONMENT_NOT_VERIFIED')
    require(all(gpu_report.get(k) is True for k in ('CPU_environment_unchanged','original_source_unchanged',
                                                  'original_ROS_overlay_unchanged')), 'PREVIOUS_PRESERVATION_FAILED')
    require(gpu_report['package_versions'] == G.VERSIONS, 'GPU_PACKAGE_VERSIONS_CHANGED')
    result['nvidia_gpus'] = G.driver_gate()
    context_path=G.locate(Path.home()/'pp_notes/aeb_runtime_context','context_*/summary.json',gpu_report['context_summary_sha256'])
    context=json.loads(context_path.read_text())
    prior_path=G.locate(Path.home()/'pp_notes/isolated_integration','isolated_*/summary.json',
                        context['previous_verification']['top_summary_sha256'],workspace_report=True)
    C=load_reference(repo,G.COLLECTOR_REVISION,'collect_aeb_runtime_context.py',G.COLLECTOR_SHA256,out)
    prior,_,snapshot=C.prior_results(prior_path)
    require(Path(prior['source_repository']).resolve()==repo, 'RUN_FROM_ORIGINAL_SOURCE_REPOSITORY')
    overlay=repo/'install/setup.bash'
    require(checksum(overlay)==prior['original_overlay_setup_sha256'], 'ROS_OVERLAY_CHANGED')
    model=Path(context['c3_model']['path'])
    require(checksum(model)==G.MODEL_SHA256, 'C3_MODEL_CHANGED')
    cpu=Path(gpu_report['cpu_python']);python=Path(gpu_report['gpu_python'])
    cpu_before=G.cpu_inventory(cpu);gpu_before=G.cpu_inventory(python)
    versions=dict((n.lower(),v) for n,v in gpu_before['packages'])
    require(all(versions.get(n)==v for n,v in G.VERSIONS.items()), 'INSTALLED_GPU_PACKAGES_CHANGED')
    source_before=C.source_snapshot(repo,snapshot['files'])
    result.update(GPU_report_sha256=args.gpu_report_sha256,gpu_python=str(python),phase='preflight')
    try:
        ports_free()
        result['runtime_packages_installed']=runtime_libraries(args.install_runtime_libs,out/'runtime_libraries.log')
        if args.archive:
            archive=args.archive.expanduser().resolve()
            require(archive.is_file(), 'LOCAL_ARCHIVE_MISSING')
            result.update(archive_sha256=checksum(archive),archive_size_bytes=archive.stat().st_size,archive_source='user_local_file')
        else:
            result['phase']='download'
            print('CARLA_STAGE=download_or_reuse',flush=True)
            archive=download(args.cache_root,result)
            result['archive_source']=URL
        result['phase']='install'
        print('CARLA_STAGE=install_or_reuse',flush=True)
        root,record=installation(args.install_parent,archive,result['archive_sha256'])
        result.update(server_root=str(root),installation=record,server_installed=True,
                      archive_sha256_is_locally_recorded_not_upstream_published=True)
        env=dict(os.environ,PYTHONDONTWRITEBYTECODE='1',PYTHONNOUSERSITE='1',
                 __NV_PRIME_RENDER_OFFLOAD='1',__GLX_VENDOR_LIBRARY_NAME='nvidia',
                 __VK_LAYER_NV_optimus='NVIDIA_only')
        for key,name in (('YOLO_CONFIG_DIR','ultralytics'),('MPLCONFIGDIR','matplotlib'),('TORCH_HOME','torch_cache'),
                         ('CUDA_CACHE_PATH','cuda_cache'),('XDG_CACHE_HOME','runtime_cache')):
            folder=out/name;folder.mkdir();env[key]=str(folder)
        starter=out/'start_server_low.sh'
        starter.write_text('set -e\nexport __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia '+
                          '__VK_LAYER_NV_optimus=NVIDIA_only\ncd '+shlex.quote(str(root))+
                          '\nexec '+shlex.join([str(root/'CarlaUE4.sh'),*SERVER_ARGS])+'\n')
        result['start_script']=str(starter)
        ports_free()
        result['phase']='server_start'
        print('CARLA_STAGE=start_Town02_Low_smoke',flush=True)
        probe=out/'server_probe.py';probe.write_text(PROBE)
        with (out/'carla_server.log').open('w') as log:
            process=subprocess.Popen(['bash',str(starter)],cwd=root,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            result['CARLA_server_started']=True
            try:
                result['server_probe']=wait_server(process,python,probe,out/'server_probe.log')
                result['NVIDIA_renderer_processes']=renderer_on_nvidia(process)
                result['phase']='C3_with_server_running'
                print('CARLA_STAGE=C3_GPU_warmup_with_server',flush=True)
                smoke=out/'gpu_smoke.py';smoke.write_text(G.SMOKE)
                smoke_report=out/'concurrent_gpu_smoke.json'
                runner=out/'run_concurrent_smoke.sh'
                runner.write_text('set -e\nsource /opt/ros/humble/setup.bash\nsource '+shlex.quote(str(overlay))+
                                  '\nexec '+shlex.join([str(python),str(smoke),str(model),G.MODEL_SHA256,
                                  json.dumps(G.VERSIONS),json.dumps(context['runtime_probe']['compiled_Object_fields']),
                                  str(smoke_report)])+'\n')
                print('CARLA_SMOKE_LOG='+str(out/'concurrent_smoke.log'),flush=True)
                with (out/'concurrent_smoke.log').open('w') as stream:
                    check=subprocess.run(['bash',str(runner)],cwd=out,env=env,stdout=stream,
                                         stderr=subprocess.STDOUT,timeout=90)
                require(check.returncode==0,'C3_GPU_SMOKE_FAILED:see concurrent_smoke.log')
                result['concurrent_gpu_smoke']=json.loads(smoke_report.read_text())
                require(result['concurrent_gpu_smoke'].get('status')=='passed','CONCURRENT_GPU_SMOKE_FAILED')
                require(process.poll() is None,'CARLA_EXITED_DURING_C3_SMOKE')
                require(any(item['GPU']==result['concurrent_gpu_smoke']['GPU']
                            for item in result['NVIDIA_renderer_processes']),'RENDERER_AND_CUDA_DEVICE_DIFFER')
                result['CARLA_C3_smoke_memory_validated']=True
            finally:
                result['owned_server_stopped']=stop_owned(process)
        result['phase']='complete'
    finally:
        result['CPU_environment_unchanged']=G.cpu_inventory(cpu)==cpu_before
        result['GPU_environment_unchanged']=G.cpu_inventory(python)==gpu_before
        result['original_source_unchanged']=C.source_snapshot(repo,snapshot['files'])==source_before
        result['original_ROS_overlay_unchanged']=checksum(overlay)==prior['original_overlay_setup_sha256']
        require(all(result[k] for k in ('CPU_environment_unchanged','GPU_environment_unchanged',
                                       'original_source_unchanged','original_ROS_overlay_unchanged')),'ORIGINAL_ENVIRONMENT_OR_SOURCE_CHANGED')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--gpu-report-sha256',required=True)
    parser.add_argument('--gpu-root',type=Path,default=Path.home()/'pp_notes/aeb_gpu_prepare')
    parser.add_argument('--install-parent',type=Path,default=Path.home()/'pp_simulators')
    parser.add_argument('--output-root',type=Path,default=Path.home()/'pp_notes/carla_server')
    parser.add_argument('--cache-root',type=Path,default=Path.home()/'pp_notes/carla_server/cache')
    parser.add_argument('--archive',type=Path)
    parser.add_argument('--install-runtime-libs',action='store_true',
                        help='Use sudo apt only for missing OpenMP/Vulkan runtimes; run the server as this normal user')
    args=parser.parse_args()
    require(re.fullmatch('[0-9a-f]{64}',args.gpu_report_sha256),'INVALID_GPU_REPORT_DIGEST')
    for name in ('gpu_root','install_parent','output_root','cache_root'):
        setattr(args,name,getattr(args,name).expanduser().resolve())
    paths=sorted({p.resolve() for p in args.gpu_root.glob('gpu_*/summary.json') if checksum(p)==args.gpu_report_sha256})
    require(paths,'GPU_REPORT_NOT_FOUND')
    report=json.loads(paths[0].read_text())
    repo=Path(subprocess.check_output(['git','rev-parse','--show-toplevel'],text=True).strip()).resolve()
    protected=(repo,Path(report['cpu_python']).parent.parent.resolve(),Path(report['gpu_venv']).resolve())
    require(all(not p.is_relative_to(root) for p in (args.install_parent,args.output_root,args.cache_root) for root in protected),
            'INSTALLATION_MUST_BE_OUTSIDE_EXISTING_REPO_AND_ENVIRONMENTS')
    args.output_root.mkdir(parents=True,exist_ok=True)
    out=Path(tempfile.mkdtemp(prefix='server_',dir=args.output_root))
    result=dict(status='error',installer_sha256=checksum(__file__),CARLA_server_started=False,ROS_nodes_started=False,
                whole_pipeline_ready=False,S2_stop_validated=False,CARLA_C3_smoke_memory_validated=False,
                smoke_map='Town02',server_arguments=SERVER_ARGS,scope='Owned server installation and small-map/black-image GPU smoke only')
    try:
        with (args.output_root/'installation.lock').open('a') as lock:
            try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            except BlockingIOError:raise ValueError('ANOTHER_SERVER_INSTALLATION_IS_RUNNING')
            prepare(args,out,result,repo,report)
        result['status']='passed';code=0
    except (Exception,KeyboardInterrupt) as error:
        result['interrupted']=isinstance(error,KeyboardInterrupt)
        result['error']=(type(error).__name__+': '+str(error)).split('?',1)[0];code=1
    write_json(out/'summary.json',result)
    page='<meta charset="utf-8"><h1>CARLA 서버 설치·GPU 동시 웜업 점검</h1><p>Town02/Low와 검은 영상 웜업입니다. 실제 S2 주행·20Hz 검증은 별도입니다.</p><pre>'
    (out/'index.html').write_text(page+escape(json.dumps(result,ensure_ascii=False,indent=2))+'</pre>')
    print('REPORT_HTML='+str(out/'index.html')+'\nRESULT_DIR='+str(out)+'\n'+
          ('CARLA_SERVER_SMOKE_PASS' if code==0 else 'CARLA_SERVER_SMOKE_FAIL'),flush=True)
    return code


if __name__=='__main__':
    raise SystemExit(main())
