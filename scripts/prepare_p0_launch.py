#!/usr/bin/env python3
"""D47 read-only P0 launch and local bag/model preparation report. No nodes/inference."""
import argparse
import hashlib
from html import escape
import importlib
import importlib.metadata
import importlib.util
import json
import os
from pathlib import Path
import platform
import subprocess
import sys
import tempfile

ROOT=Path(__file__).resolve().parents[1]
C3_SHA='ef2e6fe4712e7d8cf3b3f1d1a02fc4f1e477845d972452670aecbb89aed98c41'
REQUIRED_TOPICS={'/clock','/ego/state','/ego/camera/front/image_raw','/ego/camera/front/camera_info',
                 '/ego/lidar/points','/map/route','/map/zones','/map/static_obstacles'}


def sha(path):
    h=hashlib.sha256()
    with Path(path).open('rb') as f:
        for block in iter(lambda:f.read(1048576),b''):h.update(block)
    return h.hexdigest()


def inspect(args):
    checks=[];resources={}
    def add(name,ok,detail,required=False):
        checks.append(dict(name=name,status='passed' if ok else 'blocked' if required else 'pending',
                           required_for_core=required,detail=detail))
    launch_file=ROOT/'src/pp_bringup/launch/p0_core_trial.launch.py'
    spec=importlib.util.spec_from_file_location('p0_launch_inspection',launch_file)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    plan=module.core_plan(ROOT,sys.executable,args.lane_width,args.left_lanes)
    add('core_launch_plan',len(plan)==4,plan,True)
    imported={}
    for p in plan:
        try:
            found=importlib.import_module(p['module'])
            actual=Path(found.__file__).resolve()
            package,relative=p['module'].split('.',1)
            source=ROOT/'src'/package/package/(relative.replace('.','/')+'.py')
            same=source.is_file() and sha(actual)==sha(source)
            imported[p['name']]=dict(module=p['module'],path=str(actual),expected_source=str(source),source_matches=same)
            add('module:'+p['module'],same,imported[p['name']],True)
        except Exception as e:add('module:'+p['module'],False,str(e),True)
    proofs=[]
    for p in (Path.home()/'pp_notes/day46').glob('p0_context_*/summary.json'):
        try:
            if p.stat().st_size>2000000:continue
            m=json.loads(p.read_text())
            if m.get('status')=='passed' and m.get('case_count')==7:proofs.append((p,m))
        except (OSError,ValueError):continue
    proof=args.context_summary
    if proof is not None:
        proof=proof.expanduser();data=json.loads(proof.read_text())
    elif proofs:
        proof,data=max(proofs,key=lambda v:v[0].stat().st_mtime_ns)
    else:proof,data=None,None
    proof_ok=False
    if data is not None:
        expected=json.loads((ROOT/'docs/results/day46_p0_context_cloud_verified.json').read_text())
        cases=data.get('cases',[])
        proof_ok=(data.get('status')=='passed' and data.get('case_count')==7 and len(cases)==7
                  and {c['name'] for c in cases}=={c['name'] for c in expected['cases']}
                  and all(c.get('status')=='passed' for c in cases)
                  and data.get('provider_reference_commit')==expected['provider_reference_commit'])
        sources={}
        for path,digest in data.get('source_sha256',{}).items():
            try:
                local=Path(path);rel=local.relative_to(ROOT)
                sources[str(rel)]=local.is_file() and sha(local)==digest
            except (ValueError,OSError):sources[path]=False
        proof_ok=proof_ok and len(sources)==14 and all(sources.values())
        add('D46_source_continuity',proof_ok,dict(summary=str(proof),sources=sources),True)
    else:add('D46_source_continuity',False,'D46 passed summary not found',True)
    from pp_msgs.msg import Object,EgoState,SpeedRequest,TargetSpeed
    fields={c.__name__:c.get_fields_and_field_types() for c in (Object,EgoState,SpeedRequest,TargetSpeed)}
    add('compiled_message_fields',all(k in fields['EgoState'] for k in ('header','tick','speed','route_s')),
        fields,True)
    resources['object_velocity_unknown_field_present']='velocity_unknown' in fields['Object']
    prefixes={}
    for name in ('pp_bringup','pp_integration','pp_tracking','pp_detection','rosbag2_storage_mcap'):
        try:
            r=subprocess.run(['ros2','pkg','prefix',name],capture_output=True,text=True,timeout=5)
            prefixes[name]=r.stdout.strip() if r.returncode==0 else None
        except (OSError,subprocess.TimeoutExpired):prefixes[name]=None
        add('installed_package:'+name,prefixes[name] is not None,prefixes[name])
    resources['package_prefixes']=prefixes
    resources['python']=dict(executable=sys.executable,version=platform.python_version())
    versions={}
    for name in ('ultralytics','torch','numpy'):
        try:versions[name]=importlib.metadata.version(name)
        except importlib.metadata.PackageNotFoundError:versions[name]=None
    resources['package_versions']=versions
    add('detector_python_packages',all(versions.values()),versions)
    bag=args.bag.expanduser().resolve();metadata=bag/'metadata.yaml';bag_info=dict(path=str(bag),metadata_exists=metadata.is_file())
    try:
        import yaml
        if metadata.is_file():
            if metadata.stat().st_size>2000000:raise ValueError('BAG_METADATA_TOO_LARGE')
            b=yaml.safe_load(metadata.read_text())['rosbag2_bagfile_information']
            counts={x['topic_metadata']['name']:x['message_count'] for x in b['topics_with_message_count']}
            topics=set(counts)
            relative=b.get('relative_file_paths',[]);files=[]
            for name in relative:
                file=(bag/name).resolve()
                if not file.is_relative_to(bag):raise ValueError('BAG_PATH_OUTSIDE_FOLDER')
                files.append(dict(path=name,exists=file.is_file(),bytes=file.stat().st_size if file.is_file() else None))
            bag_info.update(storage=b.get('storage_identifier'),message_count=b.get('message_count'),
                            missing_required_topics=sorted(REQUIRED_TOPICS-topics),files=files,
                            empty_required_topics=sorted(t for t in REQUIRED_TOPICS&topics if not counts[t]))
            bag_ok=(b.get('storage_identifier')=='mcap' and bool(relative)
                    and all(f['exists'] for f in files) and not bag_info['missing_required_topics']
                    and not bag_info['empty_required_topics'] and b.get('message_count',0)>0)
        else:bag_ok=False
    except Exception as e:bag_ok=False;bag_info['error']=str(e)
    add('recorded_bag_resources',bag_ok,bag_info);resources['bag']=bag_info
    model=args.model.expanduser().resolve();model_info=dict(path=str(model),exists=model.is_file(),expected_sha256=C3_SHA)
    if model.is_file():model_info.update(bytes=model.stat().st_size,sha256=sha(model))
    add('reviewed_C3_model',model_info.get('sha256')==C3_SHA,model_info);resources['model']=model_info
    detection=ROOT/'src/pp_bringup/config/detection.yaml'
    try:
        import yaml
        config=yaml.safe_load(detection.read_text())['yolo_detector']['ros__parameters']
        resources['current_detector_config']=config
        same_model=Path(str(config.get('model',''))).expanduser().resolve()==model
        add('current_detector_selects_C3_conf_0_6',same_model and config.get('conf')==.6,
            dict(model=config.get('model'),conf=config.get('conf'),device=config.get('device'),half=config.get('half')))
    except Exception as e:add('current_detector_selects_C3_conf_0_6',False,str(e))
    resources['provider_review']='Flat ground/feet visibility and partial-object proposals remain unaccepted; core launch does not start Fusion.'
    files=[launch_file,Path(__file__).resolve(),ROOT/'scripts/run_p0_launch_preflight.sh']
    watched={str(p):sha(p) for p in files}
    return dict(status='complete',core_trial_ready=all(c['status']=='passed' for c in checks if c['required_for_core']),
                checks=checks,core_launch_plan=plan,resources=resources,source_sha256=watched,
                full_bag_launch_prepared=False,full_bag_trial_run=False,C3_model_loaded=False,
                inference_run=False,ROS_nodes_started=False,CARLA_closed_loop_run=False,
                existing_files_modified=False)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-root',type=Path,default=Path.home()/'pp_notes/day47')
    parser.add_argument('--bag',type=Path,default=Path.home()/'pp_bags/20261103_S2_d25m_vp2_seed1')
    parser.add_argument('--model',type=Path,default=Path.home()/'pp_models/carla_c3_v1.pt')
    parser.add_argument('--context-summary',type=Path)
    parser.add_argument('--lane-width',type=float,default=3.5);parser.add_argument('--left-lanes',type=int,default=1)
    args=parser.parse_args();args.output_root.mkdir(parents=True,exist_ok=True)
    out=Path(tempfile.mkdtemp(prefix='p0_launch_preflight_',dir=args.output_root))
    try:result=inspect(args);code=0;marker='P0_INTEGRATION_PREFLIGHT_COMPLETE'
    except Exception as error:result=dict(status='error',error=str(error));code=1;marker='P0_INTEGRATION_PREFLIGHT_FAIL'
    (out/'summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    rows=''.join('<tr><td>'+escape(c['name'])+'</td><td>'+c['status']+'</td><td><pre>'+escape(json.dumps(c['detail'],ensure_ascii=False,indent=2))+'</pre></td></tr>' for c in result.get('checks',[]))
    page='<meta charset="utf-8"><h1>D47 P0 launch 사전 점검</h1><p>노드를 시작하거나 bag을 재생하지 않고 실제 파일·설치 패키지·메시지·모델 해시·D46 소스 연결을 확인합니다. 모델 로딩·추론·CUDA 검사는 수행하지 않습니다.</p>'
    page+='<p>점검 상태: '+escape(result['status'])+' / P0 core 준비: '+str(result.get('core_trial_ready'))+'</p><p>전체 bag launch 연결과 지면/발·부분 객체 계약 검토는 후속입니다. pending은 확인이 더 필요한 준비 항목이며 이 완료 표시는 통합 실행 PASS가 아닙니다.</p>'
    page+='<table border="1"><tr><th>항목</th><th>상태</th><th>근거</th></tr>'+rows+'</table>'
    if result.get('error'):page+='<pre>'+escape(result['error'])+'</pre>'
    (out/'index.html').write_text(page)
    print('CORE_TRIAL_READY='+str(result.get('core_trial_ready'))+'\nREPORT_HTML='+str(out/'index.html')+'\nRESULT_DIR='+str(out)+'\n'+marker,flush=True)
    return code


if __name__=='__main__':raise SystemExit(main())
