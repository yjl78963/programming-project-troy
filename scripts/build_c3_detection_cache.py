#!/usr/bin/env python3
"""D49: infer every aligned source image and export detection-only MCAP offline."""
import argparse
from copy import deepcopy
import csv
import hashlib
from html import escape
import importlib.metadata
import inspect
import json
import math
import os
from pathlib import Path
import tempfile
import time
from types import SimpleNamespace

import check_c3_cpu_sample as C

ROOT=Path(__file__).resolve().parents[1]
DET='/perception/detections'


def require(ok,reason):
    if not ok:raise ValueError(reason)


def load_proof(path=None):
    if path is None:
        choices=[]
        for p in (Path.home()/'pp_notes/day48').glob('c3_cpu_sample_*/summary.json'):
            try:
                if p.stat().st_size<=2000000:
                    value=json.loads(p.read_text())
                    if value.get('status')=='passed':choices.append((p,value))
            except (OSError,ValueError):continue
        require(bool(choices),'D48_PASSED_PROOF_MISSING')
        path,proof=max(choices,key=lambda item:item[0].stat().st_mtime_ns)
    else:path=Path(path).expanduser().resolve();proof=json.loads(path.read_text())
    require(proof.get('status')=='passed' and proof.get('model_loaded') is True and proof.get('C3_inference_run') is True,'D48_PROOF_NOT_PASSED')
    require(proof.get('runner_sha256')==C.sha(ROOT/'scripts/check_c3_cpu_sample.py'),'D48_CHECKER_CHANGED')
    config=proof['trial_config']
    require(proof['model']['sha256']==C.C3_SHA and config['device']=='cpu' and config['half'] is False and config['conf']==.6 and config['classes']==['person'],'D48_MODEL_OR_SETTINGS_CHANGED')
    require(type(config['imgsz']) is int and 32<=config['imgsz']<=2048 and config['imgsz']%32==0,'INVALID_IMAGE_SIZE')
    require(0<config['iou']<=1 and config['min_box_height']>=0 and 0<config['contain_thresh']<=1,'INVALID_FILTER_SETTINGS')
    samples=proof.get('samples',[])
    require(type(proof.get('sample_count')) is int and 1<=proof['sample_count']<=10 and len(samples)==proof['sample_count'] and len({s['stamp_ns'] for s in samples})==len(samples),'D48_SAMPLE_PROOF_INVALID')
    for sample in samples:
        require(sample['raw_person_boxes']>=sample['kept_person_boxes']==len(sample['detections']),'D48_SAMPLE_PROOF_INVALID')
        for box in sample['detections']:verify_box(box,sample['width'],sample['height'])
    require(Path(config['model']).expanduser().resolve()==Path(proof['model']['path']).expanduser().resolve(),'D48_MODEL_PATH_MISMATCH')
    require(proof['original_config_changed'] is False and C.sha(ROOT/'src/pp_bringup/config/detection.yaml')==proof['original_config_sha256'],'ORIGINAL_CONFIG_CHANGED_SINCE_D48')
    versions={n:importlib.metadata.version(n) for n in ('ultralytics','torch','numpy')}
    require(versions==proof['runtime_versions'],'RUNTIME_CHANGED_SINCE_D48')
    return Path(path),proof


def verify_box(box,width,height):
    coords=[float(v) for v in box['xyxy']];score=float(box['score']);x0,y0,x1,y1=coords
    require(all(math.isfinite(v) for v in [*coords,score]) and 0<=x0<x1<=width and 0<=y0<y1<=height and .6<=score<=1. and box['class_name']=='person','INVALID_MODEL_BOX')


def compare_sample(expected,actual):
    require(all(actual[k]==expected[k] for k in ('tick','stamp_ns','image_index','image_sha256','width','height','encoding','raw_person_boxes','kept_person_boxes')),'D48_SAMPLE_KEYS_OR_COUNTS_CHANGED')
    require(len(expected['detections'])==len(actual['detections']),'D48_SAMPLE_BOX_COUNT_CHANGED')
    for old,new in zip(expected['detections'],actual['detections']):
        require(old['class_name']==new['class_name'] and abs(old['score']-new['score'])<=1e-4 and all(abs(a-b)<=1e-3 for a,b in zip(old['xyxy'],new['xyxy'])),'D48_SAMPLE_BOX_CHANGED')


def readback(path,rows):
    from rclpy.serialization import deserialize_message
    from pp_msgs.msg import Detection2DArray
    r=C.reader(path,[DET]);types={t.name:t.type for t in r.get_all_topics_and_types()}
    require(types=={DET:'pp_msgs/msg/Detection2DArray'},'CACHE_TOPIC_SET_CHANGED')
    count=0
    while r.has_next():
        topic,raw,timestamp=r.read_next();require(count<len(rows),'CACHE_EXTRA_MESSAGE');row=rows[count]
        require(topic==DET and timestamp==row['source_log_time_ns'] and hashlib.sha256(bytes(raw)).hexdigest()==row['serialized_sha256'],'CACHE_PAYLOAD_OR_TIMESTAMP_CHANGED')
        msg=deserialize_message(raw,Detection2DArray)
        require(msg.tick==row['tick'] and C.stamp(msg)==row['stamp_ns'] and msg.header.frame_id=='camera_front_optical' and len(msg.detections)==row['kept_person_boxes'],'CACHE_FRAME_CHANGED')
        count+=1
    require(count==len(rows),'CACHE_MESSAGES_MISSING');del r;return count


def run(args,out):
    require(1<=args.threads<=8,'INVALID_THREAD_COUNT')
    proof_path,proof=load_proof(args.proof)
    model=Path(proof['model']['path']).expanduser().resolve();require(model.is_file() and C.sha(model)==C.C3_SHA,'REVIEWED_C3_MODEL_MISSING_OR_CHANGED')
    bag,n,files=C.bag_inputs(args.bag)
    require(n==proof['source_image_count']==proof['source_ego_count'],'SOURCE_COUNT_CHANGED_SINCE_D48')
    print('C3_CACHE_STAGE=hashing_source',flush=True)
    before={str(p):C.sha(p) for p in files};require(before==proof['source_input_sha256'],'SOURCE_BYTES_CHANGED_SINCE_D48')
    proof_sha=C.sha(proof_path);config=deepcopy(proof['trial_config'])
    import yaml
    (out/'detection_c3_cpu_trial.yaml').write_text(yaml.safe_dump({'yolo_detector':{'ros__parameters':config}},allow_unicode=True))
    settings=out/'ultralytics_settings';settings.mkdir();os.environ['YOLO_CONFIG_DIR']=str(settings)
    os.environ['YOLO_AUTOINSTALL']='false';os.environ['YOLO_OFFLINE']='true';os.environ['OMP_NUM_THREADS']=str(args.threads);os.environ['MKL_NUM_THREADS']=str(args.threads)
    import numpy as np
    import torch
    import rosbag2_py
    from ultralytics import YOLO
    from ultralytics.utils import SETTINGS
    from rclpy.serialization import deserialize_message,serialize_message
    from pp_msgs.msg import EgoState,Detection2D,Detection2DArray
    from sensor_msgs.msg import Image
    from pp_detection.yolo_detector import YoloDetector
    SETTINGS.update({'sync':False});torch.set_num_threads(args.threads)
    require('mcap' in rosbag2_py.get_registered_writers(),'MCAP_WRITER_PLUGIN_MISSING')
    print('C3_CACHE_STAGE=ego_index',flush=True)
    egos={};order=[];last_tick=None;r=C.reader(bag,[C.EGO])
    while r.has_next():
        _,raw,_=r.read_next();ego=deserialize_message(raw,EgoState);stamp=C.stamp(ego)
        require(stamp>0 and stamp not in egos and ego.header.frame_id=='map','INVALID_OR_DUPLICATE_EGO')
        require(not order or stamp>order[-1] and ego.tick==last_tick+1,'EGO_ORDER_OR_GAP')
        egos[stamp]=ego.tick;order.append(stamp);last_tick=ego.tick;require(len(order)<=n,'EGO_COUNT_EXCEEDED')
    del r;require(len(order)==n,'EGO_COUNT_MISMATCH')
    print('C3_CACHE_STAGE=model_load_and_warmup',flush=True)
    started=time.monotonic();detector=YOLO(str(model));load_ms=(time.monotonic()-started)*1000
    require(len(detector.names)==80 and detector.names[0]=='person','MODEL_CLASSES_CHANGED')
    predict=dict(imgsz=config['imgsz'],conf=.6,iou=config['iou'],classes=[0],device='cpu',half=False,verbose=False,save=False)
    started=time.monotonic();detector.predict(np.zeros((720,1280,3),np.uint8),**predict);warmup_ms=(time.monotonic()-started)*1000
    require(next(detector.model.parameters()).device.type=='cpu' and next(detector.model.parameters()).dtype==torch.float32,'CPU_FP32_NOT_SELECTED')
    output=out/'detections_bag';writer=rosbag2_py.SequentialWriter();writer.open(rosbag2_py.StorageOptions(uri=str(output),storage_id='mcap'),rosbag2_py.ConverterOptions('',''));writer.create_topic(rosbag2_py.TopicMetadata(name=DET,type='pp_msgs/msg/Detection2DArray',serialization_format='cdr'))
    selector=SimpleNamespace(p=lambda name:config[name]);rows=[];sample_checks=[];samples={s['stamp_ns']:s for s in proof['samples']};r=C.reader(bag,[C.IMAGE])
    while r.has_next():
        _,raw,timestamp=r.read_next();index=len(rows);require(index<n,'IMAGE_COUNT_EXCEEDED');image=deserialize_message(raw,Image);stamp=C.stamp(image)
        require(stamp==order[index] and image.header.frame_id=='camera_front_optical','IMAGE_EGO_ORDER_OR_FRAME_MISMATCH')
        pixels=C.image_bgr(image);started=time.monotonic();result=detector.predict(pixels,**predict)[0];duration=(time.monotonic()-started)*1000
        boxes=result.boxes;raw_count=len(boxes) if boxes is not None else 0;detections=[]
        if raw_count:
            xyxy=boxes.xyxy.cpu().numpy();scores=boxes.conf.cpu().numpy();ids=boxes.cls.cpu().numpy().astype(int)
            for i in YoloDetector.filter_boxes(selector,xyxy,scores,ids):
                box=dict(class_name=detector.names[int(ids[i])],score=float(scores[i]),xyxy=[float(v) for v in xyxy[i]])
                verify_box(box,image.width,image.height);detections.append(box)
        row=dict(image_index=index,tick=egos[stamp],stamp_ns=stamp,source_log_time_ns=timestamp,width=image.width,height=image.height,encoding=image.encoding,image_sha256=hashlib.sha256(bytes(image.data)).hexdigest(),inference_ms=duration,raw_person_boxes=raw_count,kept_person_boxes=len(detections),detections=detections)
        if stamp in samples:compare_sample(samples[stamp],row);sample_checks.append(row['tick'])
        msg=Detection2DArray(header=deepcopy(image.header),tick=row['tick'])
        for d in detections:
            x0,y0,x1,y1=d['xyxy'];msg.detections.append(Detection2D(class_name='person',score=d['score'],x_min=x0,y_min=y0,x_max=x1,y_max=y1))
        payload=serialize_message(msg);row['serialized_sha256']=hashlib.sha256(bytes(payload)).hexdigest();writer.write(DET,payload,timestamp);rows.append(row)
        if len(rows)==1 or len(rows)%10==0 or len(rows)==n:print('C3_CACHE_PROGRESS='+str(len(rows))+'/'+str(n),flush=True)
    del r;del writer
    require(len(rows)==n and len(sample_checks)==proof['sample_count'],'FULL_COVERAGE_OR_SAMPLE_CHECK_MISSING')
    readback_count=readback(output,rows)
    print('C3_CACHE_STAGE=verifying_source_unchanged',flush=True)
    require(before=={str(p):C.sha(p) for p in files} and C.sha(model)==C.C3_SHA and C.sha(proof_path)==proof_sha,'SOURCE_MODEL_OR_PROOF_CHANGED')
    require(C.sha(ROOT/'src/pp_bringup/config/detection.yaml')==proof['original_config_sha256'],'ORIGINAL_CONFIG_CHANGED')
    with (out/'frames.csv').open('w',newline='') as f:
        fields=('image_index','tick','stamp_ns','source_log_time_ns','raw_person_boxes','kept_person_boxes','inference_ms','image_sha256','serialized_sha256');w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows({k:r[k] for k in fields} for r in rows)
    output_hashes={p.name:C.sha(p) for p in output.iterdir() if p.is_file()}
    report=dict(status='passed',source_bag=str(bag),source_input_sha256=before,D48_proof=str(proof_path),D48_proof_sha256=proof_sha,D48_checker_sha256=C.sha(ROOT/'scripts/check_c3_cpu_sample.py'),model=str(model),model_sha256=C.C3_SHA,runtime_versions=proof['runtime_versions'],trial_config=config,source_frames=n,processed_frames=len(rows),detection_messages=len(rows),readback_messages=readback_count,empty_detection_messages=sum(not r['kept_person_boxes'] for r in rows),frames_with_detections=sum(bool(r['kept_person_boxes']) for r in rows),detection_boxes=sum(r['kept_person_boxes'] for r in rows),matched_D48_samples=sample_checks,output_bag=str(output),output_topics=[DET],output_file_sha256=output_hashes,load_ms=load_ms,warmup_ms=warmup_ms,predict_mean_ms=float(np.mean([r['inference_ms'] for r in rows])),predict_p95_ms=float(np.percentile([r['inference_ms'] for r in rows],95)),predict_max_ms=max(r['inference_ms'] for r in rows),timing_scope='YOLO.predict CPU only; excludes bag IO, project filtering, Fusion, Risk and control',source_and_original_config_unchanged=True,model_inference_run=True,full_source_detection_inference=True,source_GT_read=False,GT_copied=False,accuracy_evaluated=False,ROS_nodes_started=False,ROS_bag_play_started=False,whole_pipeline_20hz_validated=False,CARLA_closed_loop_run=False,postprocess_source_sha256=C.sha(Path(inspect.getsourcefile(YoloDetector))),runner_sha256=C.sha(Path(__file__)))
    (output/'c3_cache_provenance.json').write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    return report


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--bag',type=Path,default=Path.home()/'pp_bags/20261103_S2_d25m_vp2_seed1');p.add_argument('--proof',type=Path);p.add_argument('--threads',type=int,default=2);p.add_argument('--output-root',type=Path,default=Path.home()/'pp_notes/day49');args=p.parse_args();args.output_root.mkdir(parents=True,exist_ok=True);out=Path(tempfile.mkdtemp(prefix='c3_detection_cache_',dir=args.output_root))
    try:result=run(args,out);code=0;marker='C3_DETECTION_CACHE_PASS'
    except Exception as e:result=dict(status='error',error=str(e),runner_sha256=C.sha(Path(__file__)));code=1;marker='C3_DETECTION_CACHE_FAIL'
    (out/'summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    page='<meta charset="utf-8"><h1>D49 C3 전체 검출 bag</h1><p>원본 전체 영상을 CPU/conf 0.6으로 오프라인 추론하고 detections 전용 MCAP을 재검사합니다. 비어 있는 검출도 한 메시지로 보존합니다. GT·위치/속도·판단·제어·20Hz READY 검증은 포함하지 않습니다.</p><p>상태: '+escape(result['status'])+'</p>'
    if result['status']=='passed':
        page+='<table border="1"><tr><th>원본</th><th>처리</th><th>검출 메시지</th><th>재읽기</th><th>빈 메시지</th><th>박스</th><th>추론 p95 ms</th></tr><tr>'+''.join('<td>'+escape(str(result[k]))+'</td>' for k in ('source_frames','processed_frames','detection_messages','readback_messages','empty_detection_messages','detection_boxes','predict_p95_ms'))+'</tr></table><p>출력 bag: '+escape(result['output_bag'])+'</p><p>D48 샘플 일치 tick: '+escape(str(result['matched_D48_samples']))+'</p>'
    else:page+='<pre>'+escape(result['error'])+'</pre>'
    (out/'index.html').write_text(page);print('REPORT_HTML='+str(out/'index.html')+'\nRESULT_DIR='+str(out)+'\n'+marker,flush=True);return code


if __name__=='__main__':raise SystemExit(main())
