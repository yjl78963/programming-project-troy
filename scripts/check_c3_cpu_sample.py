#!/usr/bin/env python3
"""D48: place only reviewed C3 bytes and infer a few aligned bag images on CPU."""
import argparse
from copy import deepcopy
import hashlib
from html import escape
import importlib.metadata
import json
import math
import os
from pathlib import Path
import tempfile
import time
from types import SimpleNamespace
import zipfile

ROOT=Path(__file__).resolve().parents[1]
C3_SHA='ef2e6fe4712e7d8cf3b3f1d1a02fc4f1e477845d972452670aecbb89aed98c41'
C3_BYTES=5605594
IMAGE='/ego/camera/front/image_raw'
EGO='/ego/state'


class ModelSourceNeeded(ValueError):pass


def sha(path):
    h=hashlib.sha256()
    with Path(path).open('rb') as f:
        for block in iter(lambda:f.read(1048576),b''):h.update(block)
    return h.hexdigest()


def reviewed_bytes(source):
    path=Path(source).expanduser()
    if path.suffix.lower()=='.zip':
        if path.stat().st_size>32*1024*1024:raise ValueError('MODEL_ARCHIVE_TOO_LARGE')
        with zipfile.ZipFile(path) as bundle:
            members=[n for n in bundle.namelist() if n in ('pp_models/carla_c3_v1.pt','carla_c3_v1.pt')]
            if len(members)!=1 or bundle.getinfo(members[0]).file_size!=C3_BYTES:raise ValueError('MODEL_ARCHIVE_CONTENT_INVALID')
            data=bundle.read(members[0])
    else:
        if path.stat().st_size!=C3_BYTES:raise ValueError('MODEL_SIZE_MISMATCH')
        data=path.read_bytes()
    if len(data)!=C3_BYTES or hashlib.sha256(data).hexdigest()!=C3_SHA:raise ValueError('MODEL_SHA_MISMATCH')
    return data


def place_model(target,source=None,search_roots=None):
    target=Path(target).expanduser()
    if target.is_symlink():raise ValueError('MODEL_TARGET_SYMLINK')
    if target.exists():
        if not target.is_file() or sha(target)!=C3_SHA:raise ValueError('EXISTING_MODEL_DIFFERS_NOT_OVERWRITTEN')
        return dict(path=str(target.resolve()),created=False,source=str(target),sha256=C3_SHA)
    candidates=[]
    if source is not None:candidates=[Path(source).expanduser()]
    else:
        roots=search_roots or [Path.home()/'pp_models',Path.home()/'Downloads',Path.home()/'다운로드']
        for root in roots:
            candidates.extend([root/'carla_c3_v1.pt',root/'pp_models/carla_c3_v1.pt'])
            candidates.extend(sorted(root.glob('pp_models-*.zip'))[:20])
    for path in dict.fromkeys(candidates):
        if not path.is_file():continue
        try:data=reviewed_bytes(path)
        except (ValueError,OSError,zipfile.BadZipFile):
            if source is not None:raise
            continue
        target.parent.mkdir(parents=True,exist_ok=True)
        with target.open('xb') as f:f.write(data)
        if sha(target)!=C3_SHA:raise ValueError('COPIED_MODEL_SHA_MISMATCH')
        return dict(path=str(target.resolve()),created=True,source=str(path.resolve()),sha256=C3_SHA)
    raise ModelSourceNeeded('C3_MODEL_SOURCE_NEEDED: 검토한 모델 ZIP 또는 carla_c3_v1.pt를 Ubuntu의 ~/Downloads에 두거나 --model-source 경로를 지정하세요.')


def file_identity(path):
    s=path.stat();return [s.st_size,s.st_mtime_ns,s.st_ino]


def bag_inputs(bag):
    import yaml
    bag=Path(bag).expanduser().resolve();metadata=bag/'metadata.yaml'
    if not metadata.is_file() or not metadata.resolve().is_relative_to(bag):raise ValueError('BAG_METADATA_MISSING_OR_OUTSIDE')
    data=yaml.safe_load(metadata.read_text())['rosbag2_bagfile_information']
    if data['storage_identifier']!='mcap':raise ValueError('MCAP_REQUIRED')
    topics={t['topic_metadata']['name']:t for t in data['topics_with_message_count']}
    if topics.get(IMAGE,{}).get('topic_metadata',{}).get('type')!='sensor_msgs/msg/Image' or topics.get(EGO,{}).get('topic_metadata',{}).get('type')!='pp_msgs/msg/EgoState':raise ValueError('IMAGE_OR_EGO_TOPIC_TYPE_MISMATCH')
    n=topics[IMAGE]['message_count']
    if type(n) is not int or not 1<=n<=5000 or topics[EGO]['message_count']!=n:raise ValueError('IMAGE_EGO_COUNT_MISMATCH')
    files=[metadata]
    for name in data['relative_file_paths']:
        p=(bag/name).resolve()
        if not p.is_relative_to(bag) or not p.is_file() or p.stat().st_size==0:raise ValueError('MISSING_OR_OUTSIDE_STORAGE_FILE')
        files.append(p)
    if len(files)<2 or len(set(files))!=len(files):raise ValueError('STORAGE_FILE_LIST_INVALID')
    return bag,n,files


def reader(bag,topics):
    import rosbag2_py
    r=rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(bag),storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
    r.set_filter(rosbag2_py.StorageFilter(topics=topics));return r


def stamp(message):
    s=message.header.stamp
    if s.sec<0 or not 0<=s.nanosec<1000000000:raise ValueError('INVALID_STAMP')
    return s.sec*1000000000+s.nanosec


def image_bgr(message):
    import numpy as np
    if message.encoding not in ('bgr8','rgb8') or message.height<=0 or message.width<=0 or message.step<message.width*3:raise ValueError('UNSUPPORTED_IMAGE_LAYOUT')
    if len(message.data)!=message.height*message.step:raise ValueError('IMAGE_DATA_SIZE_MISMATCH')
    image=np.frombuffer(message.data,dtype=np.uint8).reshape(message.height,message.step)[:,:message.width*3].reshape(message.height,message.width,3)
    return np.ascontiguousarray(image[:,:,::-1] if message.encoding=='rgb8' else image)


def run(args,out):
    if not 1<=args.samples<=10 or not 1<=args.threads<=8:raise ValueError('INVALID_SAMPLE_OR_THREAD_COUNT')
    print('C3_CPU_STAGE=model_source',flush=True)
    model_info=place_model(args.model_target,args.model_source)
    bag,n,files=bag_inputs(args.bag);identity={str(p):file_identity(p) for p in files}
    inputs={str(p):sha(p) for p in files}
    config_path=ROOT/'src/pp_bringup/config/detection.yaml';original_config_sha=sha(config_path)
    import yaml
    config=deepcopy(yaml.safe_load(config_path.read_text())['yolo_detector']['ros__parameters'])
    config.update(model=model_info['path'],device='cpu',half=False,conf=.6,publish_debug_image=False)
    (out/'detection_c3_cpu_trial.yaml').write_text(yaml.safe_dump({'yolo_detector':{'ros__parameters':config}},allow_unicode=True))
    settings_dir=out/'ultralytics_settings';settings_dir.mkdir(parents=True,exist_ok=True)
    os.environ['YOLO_CONFIG_DIR']=str(settings_dir)
    os.environ['YOLO_AUTOINSTALL']='false';os.environ['YOLO_OFFLINE']='true'
    os.environ['OMP_NUM_THREADS']=str(args.threads);os.environ['MKL_NUM_THREADS']=str(args.threads)
    import numpy as np
    import torch
    from ultralytics import YOLO
    from ultralytics.utils import SETTINGS
    SETTINGS.update({'sync':False})
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Image
    from pp_msgs.msg import EgoState
    from pp_detection.yolo_detector import YoloDetector
    torch.set_num_threads(args.threads)
    print('C3_CPU_STAGE=model_load_and_warmup',flush=True)
    started=time.monotonic();model=YOLO(model_info['path']);load_ms=(time.monotonic()-started)*1000
    names=model.names;classes=[i for i,name in names.items() if name=='person']
    if len(names)!=80 or classes!=[0]:raise ValueError('MODEL_CLASSES_CHANGED')
    started=time.monotonic();model.predict(np.zeros((720,1280,3),np.uint8),imgsz=config['imgsz'],conf=.6,iou=config['iou'],classes=classes,device='cpu',half=False,verbose=False,save=False);warmup_ms=(time.monotonic()-started)*1000
    if next(model.model.parameters()).device.type!='cpu' or next(model.model.parameters()).dtype!=torch.float32:raise ValueError('CPU_FP32_NOT_SELECTED')
    print('C3_CPU_STAGE=ego_index',flush=True)
    egos={};ticks=set();r=reader(bag,[EGO])
    while r.has_next():
        _,raw,_=r.read_next();ego=deserialize_message(raw,EgoState);key=stamp(ego)
        if key<=0 or key in egos or ego.tick in ticks or ego.header.frame_id!='map':raise ValueError('INVALID_OR_DUPLICATE_EGO')
        egos[key]=ego.tick;ticks.add(ego.tick)
        if len(egos)>n:raise ValueError('EGO_COUNT_EXCEEDED')
    del r
    if len(egos)!=n:raise ValueError('EGO_COUNT_CHANGED')
    k=min(args.samples,n);selected=sorted({round(i*(n-1)/(k-1)) for i in range(k)}) if k>1 else [0]
    print('C3_CPU_STAGE=sample_inference; image_indices='+str(selected),flush=True)
    selector=SimpleNamespace(p=lambda name:config[name]);rows=[];seen=0;r=reader(bag,[IMAGE])
    while r.has_next():
        _,raw,_=r.read_next();index=seen;seen+=1
        if index not in selected:continue
        image=deserialize_message(raw,Image);key=stamp(image)
        if key not in egos or any(v['stamp_ns']==key for v in rows):raise ValueError('SAMPLE_IMAGE_EGO_ALIGNMENT_FAILED')
        bgr=image_bgr(image);started=time.monotonic()
        result=model.predict(bgr,imgsz=config['imgsz'],conf=.6,iou=config['iou'],classes=classes,device='cpu',half=False,verbose=False,save=False)[0]
        elapsed=(time.monotonic()-started)*1000;boxes=result.boxes;kept=[];raw_count=0
        if boxes is not None and len(boxes):
            xyxy=boxes.xyxy.cpu().numpy();scores=boxes.conf.cpu().numpy();ids=boxes.cls.cpu().numpy().astype(int);raw_count=len(boxes)
            for i in YoloDetector.filter_boxes(selector,xyxy,scores,ids):
                coords=[float(v) for v in xyxy[i]];score=float(scores[i]);x0,y0,x1,y1=coords
                if not all(math.isfinite(v) for v in [*coords,score]) or not 0<=x0<x1<=image.width or not 0<=y0<y1<=image.height or not .6<=score<=1. or names[int(ids[i])]!='person':raise ValueError('INVALID_MODEL_DETECTION')
                kept.append(dict(class_name='person',score=score,xyxy=coords))
        rows.append(dict(image_index=index,tick=egos[key],stamp_ns=key,width=image.width,height=image.height,encoding=image.encoding,image_sha256=hashlib.sha256(bytes(image.data)).hexdigest(),inference_ms=elapsed,raw_person_boxes=raw_count,kept_person_boxes=len(kept),detections=kept))
        print('C3_CPU_SAMPLE='+str(egos[key])+':boxes='+str(len(kept)),flush=True)
    del r
    if seen!=n or len(rows)!=k or [v['image_index'] for v in rows]!=selected:raise ValueError('SAMPLE_COVERAGE_CHANGED')
    if any(file_identity(Path(p))!=v for p,v in identity.items()):raise ValueError('BAG_INPUT_CHANGED_DURING_CHECK')
    if sha(config_path)!=original_config_sha or sha(model_info['path'])!=C3_SHA:raise ValueError('CONFIG_OR_MODEL_CHANGED_DURING_CHECK')
    return dict(status='passed',model=model_info,runtime_versions={v:importlib.metadata.version(v) for v in ('ultralytics','torch','numpy')},trial_config=config,original_config_sha256=original_config_sha,original_config_changed=False,source_input_sha256=inputs,source_file_identity_unchanged=True,source_image_count=n,source_ego_count=len(egos),sample_count=k,samples=rows,load_ms=load_ms,warmup_ms=warmup_ms,model_loaded=True,C3_inference_run=True,source_MCAP_read=True,ROS_bag_play_started=False,ROS_nodes_started=False,GT_used=False,accuracy_evaluated=False,whole_pipeline_20hz_validated=False,full_bag_inference_run=False,production_launch_changed=False,pp_integration_required_for_this_check=False)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--bag',type=Path,default=Path.home()/'pp_bags/20261103_S2_d25m_vp2_seed1');p.add_argument('--model-source',type=Path);p.add_argument('--model-target',type=Path,default=Path.home()/'pp_models/carla_c3_v1.pt');p.add_argument('--output-root',type=Path,default=Path.home()/'pp_notes/day48');p.add_argument('--samples',type=int,default=3);p.add_argument('--threads',type=int,default=2);args=p.parse_args();args.output_root.mkdir(parents=True,exist_ok=True);out=Path(tempfile.mkdtemp(prefix='c3_cpu_sample_',dir=args.output_root))
    try:result=run(args,out);code=0;marker='C3_CPU_SAMPLE_CHECK_PASS'
    except ModelSourceNeeded as e:result=dict(status='needs_model_source',error=str(e));code=2;marker='C3_CPU_SAMPLE_CHECK_NEEDS_MODEL'
    except Exception as e:result=dict(status='error',error=str(e));code=1;marker='C3_CPU_SAMPLE_CHECK_FAIL'
    result['runner_sha256']=sha(Path(__file__));(out/'summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    rows=''.join('<tr><td>'+str(v['tick'])+'</td><td>'+str(v['kept_person_boxes'])+'</td><td>'+format(v['inference_ms'],'.3f')+'</td></tr>' for v in result.get('samples',[]))
    html='<meta charset="utf-8"><h1>D48 C3 CPU 샘플 검사</h1><p>검토한 해시의 C3를 CPU/FP32, conf 0.6으로 검사합니다. bag의 첫·중간·마지막 영상 중 기본 3장만 추론하며 전체 재생·정확도·20Hz 판정은 수행하지 않습니다. 기존 detection.yaml과 YOLO11n을 바꾸지 않습니다.</p><p>상태: '+escape(result['status'])+'</p><table border="1"><tr><th>tick</th><th>person</th><th>추론 ms</th></tr>'+rows+'</table>'
    if result.get('error'):html+='<pre>'+escape(result['error'])+'</pre>'
    (out/'index.html').write_text(html);print('REPORT_HTML='+str(out/'index.html')+'\nRESULT_DIR='+str(out)+'\n'+marker,flush=True);return code


if __name__=='__main__':raise SystemExit(main())
