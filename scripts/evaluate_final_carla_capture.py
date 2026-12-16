#!/usr/bin/env python3
"""Extract actual bag samples, events and optional video; never replay control."""
import argparse
import csv
import json
import math
from pathlib import Path
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/pp_eval'))
from final_validation_core import frame_metrics, load_receipts, sha, summarize
from replay_recorded_recovery import ns, records, source_files

TOPICS={'/map/route','/map/static_obstacles','/ego/state','/clock','/control/target_speed','/control/cmd','/system/mode',
        '/system/health','/sim/events','/sim/fault','/planning/risk_status','/planning/uncertainty_status',
        '/perception/detections','/sim/gt/actors','/planning/aeb_status','/perception/fusion_status','/planning/occluder_status',
        '/system/supervisor_response_grace','/planning/zone_info','/planning/speed_requests','/planning/risk'}
FIELDS=['tick','stamp_ns','route_s','ego_front_route_s','speed','accel','target_count','target_speed',
        'emergency','source','mode','mode_reason','risk_status','aeb_status','fusion_status',
        'occluder_status','objects_count','front_clearance_m','processing_ns',
        'geometry_covered','command_received','response_grace','diagnostic_values_json',
        'risk_request_count','risk_target_speed','risk_emergency','risk_reason',
        'risk_decision','critical_track_id','object_track_ids',
        'zone_request_count','zone_target_speed','zone_reason','zone_info_count','zone_type',
        'zone_speed_limit','zone_candidates_json','mode_count','cmd_count','throttle','brake',
        'health_count','camera_ok','camera_ticks_since_last','ego_state_ok',
        'perception_judgment_ns','perception_inputs_current','map_candidate_reference_json','map_reference_status','gt_visibility_frame_available','gt_count','detection_count','ground_truth_json','predictions_json']


def read_bag(bag,ego_lateral_offset=0.):
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    selected=TOPICS|{'/perception/objects'}
    contexts={'/map/route':[],'/map/static_obstacles':[]};ego_messages={};ego=[]; events=[]; faults=[]; outputs={}; diagnostics={}; clocks=set(); counts={}
    types={}; classes={}
    for topic,kind,raw,_ in records(source_files(bag),selected):
        if topic in types and types[topic]!=kind:
            raise ValueError('BAG_TOPIC_TYPE_CHANGED')
        types[topic]=kind
        if kind not in classes:
            classes[kind]=get_message(kind)
        message=deserialize_message(raw,classes[kind])
        counts[topic]=counts.get(topic,0)+1
        if topic=='/clock':
            clocks.add(ns(message.clock));continue
        if kind=='std_msgs/msg/String':
            values=json.loads(message.data)
            if 'tick' in values and 'stamp_ns' in values:
                key=(int(values['tick']),int(values['stamp_ns']))
                diagnostics.setdefault((topic,key),[]).append(dict(message=str(values.get('reason','')),values=values))
            continue
        stamp=ns(message.header.stamp)
        if topic in contexts:
            contexts[topic].append((stamp,message));continue
        if hasattr(message,'tick'):
            key=(int(message.tick),stamp)
            if topic=='/ego/state':
                ego_messages[key]=message
                ego.append(dict(tick=key[0],stamp_ns=stamp,route_s=message.route_s,
                                speed=message.speed,accel=message.accel))
            elif topic=='/sim/events':
                events.append(dict(tick=key[0],stamp_ns=stamp,event=message.event,
                                   actor_id=message.actor_id,value=message.value,detail=message.detail))
            elif topic=='/sim/fault':
                faults.append(dict(tick=key[0],stamp_ns=stamp,fault_id=message.fault_id,
                                   target=message.target,active=message.active))
            else:
                outputs.setdefault((topic,key),[]).append(message)
        elif hasattr(message,'status'):
            for item in message.status:
                values={v.key:v.value for v in item.values}
                if 'tick' in values:
                    key=(int(values['tick']),stamp)
                    diagnostics.setdefault((topic,key),[]).append(dict(message=item.message,values=values))
    for row in ego:
        if row['stamp_ns'] not in clocks:
            raise ValueError('EGO_CLOCK_NOT_RECORDED')
        key=(row['tick'],row['stamp_ns'])
        row.update(map_candidate_reference_json=None,map_reference_status='MISSING_REFERENCE')
        route=next((m for t,m in reversed(contexts['/map/route']) if t<=row['stamp_ns']),None)
        row['_route_xy'] = [(p.pose.position.x,p.pose.position.y) for p in route.poses] if route else None
        obstacles=next((m for t,m in reversed(contexts['/map/static_obstacles']) if t<=row['stamp_ns']),None)
        if route is not None and obstacles is not None:
            from pp_planning.zone_info_node import route_points,obstacle_boxes
            from pp_planning.occlusion_core import evaluate_occlusions
            reference=evaluate_occlusions(route_points(route),obstacle_boxes(obstacles),row['route_s'],
                ego_half_width=1.,margin=0.,rear_buffer=3.,ego_lateral_offset=ego_lateral_offset)
            if reference.valid:
                row['map_candidate_reference_json']=json.dumps([dict(id=c.obstacle_id,s_start=c.s_start,s_end=c.s_end,lateral_gap=c.lateral_gap) for c in reference.candidates])
                row['map_reference_status']='ACTUAL_DRIVING_LINE_MAP_REFERENCE'
        targets=outputs.get(('/control/target_speed',key),[])
        modes=outputs.get(('/system/mode',key),[])
        commands=outputs.get(('/control/cmd',key),[])
        health=outputs.get(('/system/health',key),[])
        cameras=[s for s in health[0].sensors if s.name=='camera_front'] if len(health)==1 else []
        row.update(mode_count=len(modes),cmd_count=len(commands),
            throttle=commands[0].throttle if len(commands)==1 else None,
            brake=commands[0].brake if len(commands)==1 else None,
            health_count=len(health),camera_ok=cameras[0].ok if len(cameras)==1 else None,
            camera_ticks_since_last=cameras[0].ticks_since_last if len(cameras)==1 else None,
            ego_state_ok=health[0].ego_state_ok if len(health)==1 else None)
        objects_=outputs.get(('/perception/objects',key),[])
        risk_requests=[m for m in outputs.get(('/planning/speed_requests',key),[]) if m.source=='risk']
        risks=outputs.get(('/planning/risk',key),[])
        truths=outputs.get(('/sim/gt/actors',key),[])
        detections=outputs.get(('/perception/detections',key),[])
        from dataclasses import asdict
        from pp_eval.detection_bag import frame_from_messages
        detection_frame=frame_from_messages(ego_messages[key],truths[0] if len(truths)==1 else None,
                                            detections[0] if len(detections)==1 else None)
        row.update(gt_count=len(truths),detection_count=len(detections),
            ground_truth_json=json.dumps([asdict(t) for t in detection_frame.ground_truth]) if detection_frame.ground_truth is not None else None,
            predictions_json=json.dumps([asdict(p) for p in detection_frame.predictions]) if detection_frame.predictions is not None else None)
        zone_requests=[m for m in outputs.get(('/planning/speed_requests',key),[]) if m.source=='zone']
        zones=outputs.get(('/planning/zone_info',key),[])
        row.update(zone_request_count=len(zone_requests),
            zone_target_speed=zone_requests[0].speed if len(zone_requests)==1 else None,
            zone_reason=zone_requests[0].reason if len(zone_requests)==1 else None,
            zone_info_count=len(zones),zone_type=zones[0].zone_type if len(zones)==1 else None,
            zone_speed_limit=zones[0].speed_limit if len(zones)==1 else None,
            zone_candidates_json=json.dumps([dict(id=c.obstacle_id,s_start=c.s_start,s_end=c.s_end,
                lateral_gap=c.lateral_gap,cleared=c.cleared) for c in zones[0].occlusions]) if len(zones)==1 else None)
        risk_decision=None
        if len(risks)==1:
            risk_decision=next((name for name in ('FREE','OCCLUSION_STOPPABLE','OCCLUSION_PASS_FIRST','PEDESTRIAN_YIELD') if risks[0].decision==getattr(risks[0],name)),None)
        row.update(risk_decision=risk_decision,
                   critical_track_id=risks[0].critical_track_id if len(risks)==1 else None,
                   object_track_ids=json.dumps([o.track_id for o in objects_[0].objects if o.class_name=='person'
                       and .5<=o.confidence<=1. and o.num_points>=3 and o.age>=2
                       and all(math.isfinite(v) for v in (o.position.x,o.position.y,o.position.z,
                           o.velocity.x,o.velocity.y,o.velocity.z,o.distance)) and o.distance>=0.]) if len(objects_)==1 else None)
        row.update(risk_request_count=len(risk_requests),
                   risk_target_speed=risk_requests[0].speed if len(risk_requests)==1 else None,
                   risk_emergency=risk_requests[0].emergency if len(risk_requests)==1 else None,
                   risk_reason=risk_requests[0].reason if len(risk_requests)==1 else None)
        row.update(target_count=len(targets),target_speed=targets[0].speed if len(targets)==1 else None,
                   emergency=targets[0].emergency if len(targets)==1 else None,
                   source=targets[0].source if len(targets)==1 else None,
                   mode=modes[0].mode if len(modes)==1 else None,
                   mode_reason=modes[0].reason if len(modes)==1 else None,
                   objects_count=len(objects_[0].objects) if len(objects_)==1 else None)
        for label,topic in [('risk_status','/planning/risk_status'),('aeb_status','/planning/aeb_status'),
                            ('fusion_status','/perception/fusion_status'),('occluder_status','/planning/occluder_status')]:
            row[label]=' | '.join(item['message'] for item in diagnostics.get((topic,key),[]))
        row['response_grace']=' | '.join(item['message'] for item in diagnostics.get(('/system/supervisor_response_grace',key),[]))
        row['diagnostic_values_json']=json.dumps({t:items for (t,k),items in diagnostics.items() if k==key},ensure_ascii=False,separators=(',',':'))
    return ego,events,faults,counts


def export_video(bag, path, fps=20., end_stamp_ns=None):
    """Constant-dt video; preserve original frame stamps in a separate index."""
    import cv2
    import numpy as np
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Image
    writer=None;index=[];shape=None
    period=round(1e9/fps)
    def missing_frame(stamp):
        image=np.zeros((shape[1],shape[0],3),dtype=np.uint8)
        cv2.putText(image,"MISSING CAMERA FRAME",(10,40),cv2.FONT_HERSHEY_SIMPLEX,
                    .7,(0,0,255),2)
        writer.write(image)
        index.append(dict(frame=len(index),stamp_ns=stamp,kind="missing_camera_placeholder"))
    try:
        for _,kind,raw,_ in records(source_files(bag),{'/ego/camera/front/image_raw'}):
            if kind!='sensor_msgs/msg/Image':
                raise ValueError('VIDEO_TOPIC_TYPE_MISMATCH')
            msg=deserialize_message(raw,Image)
            channels={'bgra8':4,'rgba8':4,'bgr8':3,'rgb8':3}.get(msg.encoding)
            if not channels or msg.step<msg.width*channels or len(msg.data)!=msg.step*msg.height:
                raise ValueError('VIDEO_ENCODING_OR_STRIDE_UNSUPPORTED')
            frame=np.frombuffer(msg.data,dtype=np.uint8).reshape(msg.height,msg.step)[:,:msg.width*channels]
            frame=frame.reshape(msg.height,msg.width,channels)
            if msg.encoding in ('rgb8','rgba8'):
                frame=frame[:,:,:3][:,:,::-1]
            else:
                frame=frame[:,:,:3]
            stamp=ns(msg.header.stamp)
            if index:
                delta=stamp-index[-1]['stamp_ns']
                steps=round(delta/period)
                if steps<1 or steps>100000 or abs(delta-steps*period)>1000:
                    raise ValueError('VIDEO_NONMONOTONIC_STAMP_OR_WRONG_FPS')
                for _ in range(steps-1):
                    missing_frame(index[-1]['stamp_ns']+period)
            if writer is None:
                shape=(msg.width,msg.height)
                writer=cv2.VideoWriter(str(path),cv2.VideoWriter_fourcc(*'mp4v'),fps,shape)
                if not writer.isOpened():
                    raise RuntimeError('VIDEO_CODEC_UNAVAILABLE')
            if shape!=(msg.width,msg.height):
                raise ValueError('VIDEO_SIZE_CHANGED')
            writer.write(np.ascontiguousarray(frame))
            index.append(dict(frame=len(index),stamp_ns=stamp,kind='recorded_camera'))
        if index and end_stamp_ns is not None:
            trailing=round((end_stamp_ns-index[-1]['stamp_ns'])/period)
            if trailing>100000:
                raise ValueError('VIDEO_TRAILING_GAP_TOO_LARGE')
            for _ in range(max(0,trailing)):
                missing_frame(index[-1]['stamp_ns']+period)
    except BaseException:
        if writer is not None:
            writer.release();writer=None
        path.unlink(missing_ok=True)
        raise
    finally:
        if writer is not None:
            writer.release()
    if not index:
        raise ValueError('NO_CAMERA_FRAMES')
    path.with_suffix('.frames.json').write_text(json.dumps(index,indent=2)+'\n')
    return dict(path=path.name,frames=len(index),fps=fps,sha256=sha(path),
                missing_camera_placeholders=sum(r['kind']!='recorded_camera' for r in index))


def evaluate(capture, output, video=False):
    capture=Path(capture).resolve();output=Path(output).resolve()
    if output.exists():
        raise ValueError('EVALUATION_OUTPUT_EXISTS')
    if output.is_relative_to(capture/'bag'):
        raise ValueError('OUTPUT_INSIDE_SOURCE_BAG')
    manifest=json.loads((capture/'capture.json').read_text())
    if manifest.get('schema')!='troy.final.carla.v2':
        raise ValueError('UNSUPPORTED_CAPTURE_SCHEMA')
    files=source_files(capture/'bag')
    before={p.name:sha(p) for p in files}
    recorded=manifest.get('bag_sha256')
    if recorded is not None and before!=recorded:
        raise ValueError('BAG_HASH_MISMATCH')
    scenario_path=capture/'scenario.yaml'
    if sha(scenario_path)!=manifest['scenario_sha256']:
        raise ValueError('SCENARIO_HASH_MISMATCH')
    import yaml
    scenario=yaml.safe_load(scenario_path.read_text())
    receipt_path=capture/'bridge_evaluation.jsonl'
    meta,receipts=(None,{})
    if receipt_path.exists():
        expected=manifest.get('bridge_receipt_sha256')
        if expected is None or sha(receipt_path)!=expected:
            raise ValueError('RECEIPT_HASH_MISMATCH_OR_UNDECLARED')
        meta,receipts=load_receipts(receipt_path,manifest['run_id'],manifest['scenario_sha256'])
    rows,events,faults,counts=read_bag(capture/'bag',float(scenario.get('route',{}).get('ego_offset',0.)))
    for row in rows:
        row.update(frame_metrics(row,receipts.get(row['tick'])))
    if receipts and set(receipts)-{r['tick'] for r in rows}:
        raise ValueError('RECEIPTS_WITHOUT_RECORDED_EGO')
    report=summarize(rows,events,scenario)
    report.update(run_id=manifest['run_id'],case=manifest['case'],method=manifest['method'],
        capture_status=manifest['status'],parameters_verified=manifest.get('parameters_verified',False),
        source_head=manifest['head'],bag_sha256=before,
        bridge_receipt_sha256=sha(receipt_path) if receipt_path.exists() else None,
        selected_topic_counts=counts,target_missing_or_duplicate_ticks=[r['tick'] for r in rows if r['target_count']!=1],
        fault_events=faults,video=None)
    if meta:
        report['geometry_metadata']=meta
    output.mkdir(parents=True)
    with (output/'ticks.csv').open('w',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=FIELDS)
        writer.writeheader()
        writer.writerows({k:r.get(k) for k in FIELDS} for r in rows)
    (output/'events.json').write_text(json.dumps(dict(events=events,faults=faults),ensure_ascii=False,indent=2)+'\n')
    report['outputs_sha256']={name:sha(output/name) for name in ('ticks.csv','events.json')}
    if video:
        try:
            report['video']=export_video(capture/'bag',output/'camera.mp4',end_stamp_ns=rows[-1]['stamp_ns'])
        except Exception as error:
            report['video_error']=str(error)
    if before!={p.name:sha(p) for p in files}:
        raise ValueError('BAG_CHANGED_DURING_EVALUATION')
    (output/'summary.json').write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    return report


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--capture',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--video',action='store_true')
    a=p.parse_args()
    try:
        report=evaluate(a.capture,a.output,a.video)
        print('FINAL_CAPTURE_EVALUATED',a.output)
        return 2 if report.get('video_error') else 0
    except Exception as error:
        print(type(error).__name__+': '+str(error),file=sys.stderr)
        return 2


if __name__=='__main__':
    raise SystemExit(main())
