#!/usr/bin/env python3
"""Offline, hash-verified raw sensor support audit; never publishes control or reads GT."""
import argparse
import base64
from collections import Counter
from dataclasses import asdict
import csv
import hashlib
import json
import math
import re
from pathlib import Path
from statistics import median
import struct
import subprocess
import sys
import zlib

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src/pp_tracking'))
from pp_tracking.fusion_distance_core import Detection, Plane, Policy, fuse, _project_scalar_cloud
from pp_tracking.fusion_tracking_core import FusionTracking, PositionPolicy
from replay_recorded_recovery import digest, records, source_files

EGO = '/ego/state'
IMAGE = '/ego/camera/front/image_raw'
INFO = '/ego/camera/front/camera_info'
POINTS = '/ego/lidar/points'
DETECTIONS = '/perception/detections'
REQUIRED = (IMAGE, INFO, POINTS, DETECTIONS)
TYPES = {EGO:'pp_msgs/msg/EgoState', IMAGE:'sensor_msgs/msg/Image', INFO:'sensor_msgs/msg/CameraInfo',
    POINTS:'sensor_msgs/msg/PointCloud2', DETECTIONS:'pp_msgs/msg/Detection2DArray',
    '/clock':'rosgraph_msgs/msg/Clock', '/tf':'tf2_msgs/msg/TFMessage', '/tf_static':'tf2_msgs/msg/TFMessage',
    '/perception/fusion_status':'diagnostic_msgs/msg/DiagnosticArray'}
CONFIG = 'src/pp_bringup/config/fusion_tracker.yaml'
GEOMETRY_SOURCES = ('src/pp_tracking/pp_tracking/fusion_distance_core.py',
    'src/pp_tracking/pp_tracking/fusion_tracking_core.py', 'src/pp_tracking/pp_tracking/fusion_ros_adapter.py')


def policies(capture):
    """Reconstruct pinned config, and require the geometry used here to match it."""
    import yaml
    manifest = json.loads(capture.read_text())
    if not re.fullmatch('[0-9a-f]{40}',manifest.get('head','')):
        raise ValueError('FULL_CAPTURE_COMMIT_SHA_REQUIRED')
    raw = subprocess.check_output(['git','show',manifest['head']+':'+CONFIG],cwd=ROOT)
    if hashlib.sha256(raw).hexdigest() != manifest['source_sha256'].get(CONFIG):
        raise ValueError('PINNED_CONFIG_HASH_MISMATCH')
    for name in GEOMETRY_SOURCES:
        if digest(ROOT/name) != manifest['source_sha256'].get(name):
            raise ValueError('AUDIT_GEOMETRY_DIFFERS_FROM_CAPTURE:'+name)
    p = yaml.safe_load(raw)['fusion_tracker']['ros__parameters']
    distance = Policy(*(p['d_'+n] for n in ('min_range','max_range','min_height','max_height',
        'min_points','cluster_gap','max_depth_span','min_depth')))
    position = PositionPolicy(*(p['p_'+n] for n in ('max_depth_error','max_range','min_ray_slope')))
    return manifest, distance, position, p['max_points']


def ground_ray_depth(box, camera, optical, ground):
    r, t = optical.rotation, optical.translation
    transpose = tuple(zip(*r))
    origin = tuple(-sum(a*b for a,b in zip(row,t)) for row in transpose)
    ray = ((.5*(box.xmin+box.xmax)-camera.cx)/camera.fx,
           (box.ymax-camera.cy)/camera.fy, 1.)
    ray = tuple(sum(a*b for a,b in zip(row,ray)) for row in transpose)
    denominator = sum(a*b for a,b in zip(ground.normal,ray))
    height = sum(a*b for a,b in zip(ground.normal,origin))+ground.offset
    depth = -height/denominator if denominator < 0 and height > 0 else None
    return dict(origin_base=origin, direction_base=ray, ground_depth_optical=depth,
        qualification='Conditional flat-ground, box-bottom model; not a location bound or off-path certificate.')


def audit_geometry(boxes, points, camera, lidar, optical, ego, ground, distance, position, margin):
    fused = fuse(boxes,points,camera,lidar,optical,ground,policy=distance)
    if not fused.valid:
        raise ValueError('FUSION_INPUT_INVALID:'+fused.reason)
    projected = []
    for u,v,depth,base,radius in _project_scalar_cloud(points,camera,lidar,optical,ground,distance):
        owners = [i for i,b in enumerate(boxes) if b.xmin<=u<b.xmax and b.ymin<=v<b.ymax]
        projected.append(dict(u=u,v=v,depth_optical=depth,x_base=base[0],y_base=base[1],z_base=base[2],
            range_base=radius,owners=owners))
    core = FusionTracking.__new__(FusionTracking)
    core.distance_policy, core.position_policy = distance, position
    audits = []
    for i,(box,estimate) in enumerate(zip(boxes,fused.estimates)):
        owned = sorted((p for p in projected if p['owners']==[i]),
            key=lambda p:(p['depth_optical'],p['x_base'],p['y_base'],p['z_base'],p['range_base']))
        groups = []
        for p in owned:
            if not groups or p['depth_optical']-groups[-1][-1]['depth_optical']>distance.cluster_gap:
                groups.append([])
            groups[-1].append(p)
        clusters = [dict(points=len(g),minimum=g[0]['depth_optical'],maximum=g[-1]['depth_optical'],
            median=median(p['depth_optical'] for p in g),span=g[-1]['depth_optical']-g[0]['depth_optical'],
            meets_min_points=len(g)>=distance.min_points) for g in groups]
        reason = estimate.reason
        foot_visible = margin < 0 or box.ymax < camera.height-margin
        observation = None
        if reason == 'SUPPORTED':
            if not foot_visible:
                reason = 'FOOT_MODEL_UNCONFIRMED'
            else:
                try:
                    observation = asdict(core.foot_position(box,estimate,camera,optical,ego,ground))
                    reason = 'POSITION_SUPPORTED_CONDITIONAL_MODEL'
                except ValueError as error:
                    reason = str(error)
        ray = ground_ray_depth(box,camera,optical,ground)
        audits.append(dict(index=i,bbox=asdict(box),estimate=asdict(estimate),clusters=clusters,
            exclusive_points=len(owned),shared_points=sum(i in p['owners'] and len(p['owners'])>1 for p in projected),
            ground_ray=ray,depth_residual=(ray['ground_depth_optical']-estimate.depth_optical
                if ray['ground_depth_optical'] is not None and estimate.depth_optical is not None else None),
            conditional_position=observation,reason=reason,foot_visible_model=foot_visible))
    return dict(boxes=audits,input_points=len(points),post_filter_projected_points=len(projected),
        camera=asdict(camera),lidar_to_base=asdict(lidar),base_to_optical=asdict(optical),
        ego_base_to_map=asdict(ego),ground_model=asdict(ground),distance_policy=asdict(distance),
        position_policy=asdict(position),feet_margin_px=margin), projected


def overlay(image, report, projected, path):
    """Standalone raw RGB + support points SVG; no inference or image resampling."""
    def chunk(kind,data):
        return struct.pack('>I',len(data))+kind+data+struct.pack('>I',zlib.crc32(kind+data)&0xffffffff)
    scanlines = []
    for y in range(image.height):
        row = bytes(image.data[y*image.step:y*image.step+image.width*3])
        if image.encoding == 'bgr8':
            row = bytes(v for i in range(0,len(row),3) for v in (row[i+2],row[i+1],row[i]))
        scanlines.append(b'\x00'+row)
    png = b'\x89PNG\r\n\x1a\n'+chunk(b'IHDR',struct.pack('>IIBBBBB',image.width,image.height,8,2,0,0,0))
    png += chunk(b'IDAT',zlib.compress(b''.join(scanlines)))+chunk(b'IEND',b'')
    parts = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{image.width}" height="{image.height}" viewBox="0 0 {image.width} {image.height}">',
        '<image width="100%" height="100%" href="data:image/png;base64,'+base64.b64encode(png).decode()+'"/>']
    for p in projected:
        color = 'yellow' if len(p['owners'])>1 else 'cyan' if p['owners'] else '#888888'
        parts.append(f'<circle cx="{p["u"]:.3f}" cy="{p["v"]:.3f}" r="1.3" fill="{color}"/>')
    for b in report['boxes']:
        box=b['bbox'];x,y=box['xmin'],box['ymin']
        parts.append(f'<rect x="{x}" y="{y}" width="{box["xmax"]-x}" height="{box["ymax"]-y}" fill="none" stroke="red" stroke-width="2"/>')
        parts.append(f'<text x="{x}" y="{max(12,y-3)}" fill="red" font-size="12">{b["index"]}: {b["reason"]}</text>')
    path.write_text('\n'.join(parts+['</svg>'])+'\n')


def audit_bag(bag, capture, ticks, output, *, synthetic=False, margin=2., ground_z=0., images=False):
    from rclpy.serialization import deserialize_message, serialize_message
    from rclpy.duration import Duration
    from rclpy.time import Time
    from rosidl_runtime_py.utilities import get_message
    from tf2_ros import Buffer
    from pp_tracking.fusion_ros_adapter import header, stamp_ns, transform, camera_model, xyz_points
    if not ticks or len(ticks)>16 or len(set(ticks))!=len(ticks) or any(type(t) is not int or t<0 for t in ticks):
        raise ValueError('SELECT_1_TO_16_UNIQUE_TICKS')
    if not all(math.isfinite(v) for v in (margin,ground_z)):
        raise ValueError('NONFINITE_MODEL_ASSUMPTION')
    bag,capture,output = Path(bag).resolve(),Path(capture).resolve(),Path(output).resolve()
    files = source_files(bag)
    parent = bag if bag.is_dir() else bag.parent
    if output.is_relative_to(parent) or capture.is_relative_to(output):
        raise ValueError('OUTPUT_MUST_NOT_CONTAIN_OR_MODIFY_INPUTS')
    if output.exists():
        raise ValueError('OUTPUT_EXISTS')
    fixture = (parent/'.synthetic_fixture.json').exists()
    if fixture and not synthetic:
        raise ValueError('SYNTHETIC_INPUT_REQUIRES_FIXTURE_MODE')
    tool_hashes = {str(p.relative_to(ROOT)):digest(p) for p in (Path(__file__).resolve(),ROOT/'scripts/replay_recorded_recovery.py')}
    capture_hash = digest(capture)
    geometry_hashes = {n:digest(ROOT/n) for n in GEOMETRY_SOURCES}
    manifest,distance,position,maximum = policies(capture)
    hashes = {p.name:digest(p) for p in files}
    if hashes != manifest['bag_sha256']:
        raise ValueError('BAG_HASH_MISMATCH_USE_ORIGINAL_RECORDING')
    classes = {n:get_message(k) for n,k in TYPES.items()}
    def decoded(topics):
        for topic,kind,raw,log in records(files,topics):
            if kind != TYPES[topic]:
                raise ValueError('TOPIC_TYPE_MISMATCH:'+topic)
            yield topic,deserialize_message(raw,classes[topic]),raw,log
    egos = {}
    previous = None
    for _,ego,_,_ in decoded({EGO}):
        key = (ego.tick,stamp_ns(ego))
        header(ego,'map',ego)
        if key[1]<=0 or (previous and (key[0]<=previous[0] or key[1]<=previous[1])):
            raise ValueError('NON_MONOTONIC_OR_DUPLICATE_EGO_SESSION')
        previous = key
        if ego.tick in ticks:
            egos[ego.tick] = ego
    if set(egos)!=set(ticks):
        raise ValueError('REQUESTED_EGO_TICKS_MISSING')
    stamps = {stamp_ns(e):t for t,e in egos.items()}
    packets = {t:{name:[] for name in REQUIRED} for t in ticks}
    clocks, original, cdr_hashes = Counter(), {t:[] for t in ticks}, {t:{} for t in ticks}
    buffer = Buffer(cache_time=Duration(nanoseconds=max(stamps)-min(stamps)+2_000_000_000))
    static, dynamic, parents = {}, {}, {}
    for topic,msg,raw,_ in decoded(set(TYPES)-{EGO}):
        if topic in ('/tf','/tf_static'):
            for tf in msg.transforms:
                stamp = tf.header.stamp.sec*10**9+tf.header.stamp.nanosec
                if tf.header.stamp.sec<0 or not 0<=tf.header.stamp.nanosec<10**9:
                    raise ValueError('INVALID_TF_STAMP')
                edge = (tf.header.frame_id,tf.child_frame_id)
                if not all(edge) or edge[0]==edge[1]:
                    raise ValueError('INVALID_TF_EDGE')
                if edge[1] in parents and parents[edge[1]]!=edge[0]:
                    raise ValueError('CONFLICTING_TF_PARENT')
                parents[edge[1]]=edge[0]
                transform(edge[1],edge[0],tf.transform.translation,tf.transform.rotation)
                encoded = serialize_message(tf.transform)
                if topic=='/tf_static':
                    if edge in static and static[edge]!=encoded:
                        raise ValueError('CONFLICTING_STATIC_TF')
                    static[edge] = encoded
                    buffer.set_transform_static(tf,'raw_support_audit')
                elif min(stamps)-2_000_000_000<=stamp<=max(stamps):
                    key = (*edge,stamp)
                    if key in dynamic and dynamic[key]!=encoded:
                        raise ValueError('CONFLICTING_DYNAMIC_TF')
                    dynamic[key] = encoded
                    buffer.set_transform(tf,'raw_support_audit')
            continue
        if topic=='/clock' and (msg.clock.sec<0 or not 0<=msg.clock.nanosec<10**9):
            raise ValueError('INVALID_CLOCK_STAMP')
        stamp = msg.clock.sec*10**9+msg.clock.nanosec if topic=='/clock' else stamp_ns(msg)
        tick = stamps.get(stamp)
        if tick is None:
            # A wrong detection stamp must not silently become a received-empty frame.
            if topic==DETECTIONS and msg.tick in packets:
                packets[msg.tick][topic].append(msg)
            continue
        if topic=='/clock':
            clocks[tick]+=1
        elif topic=='/perception/fusion_status':
            original[tick].extend(dict(message=s.message,values={v.key:v.value for v in s.values})
                for s in msg.status if s.name=='fusion_tracker')
        else:
            packets[tick][topic].append(msg)
            cdr_hashes[tick].setdefault(topic,[]).append(hashlib.sha256(raw).hexdigest())
    output.mkdir(parents=True)
    frames = []
    for tick in sorted(ticks):
        ego=egos[tick];stamp=stamp_ns(ego)
        frame=dict(tick=tick,stamp_ns=stamp,original_fusion_status=original[tick],source_CDR_sha256=cdr_hashes[tick])
        try:
            if clocks[tick]!=1 or any(len(v)!=1 for v in packets[tick].values()):
                raise ValueError('MISSING_OR_DUPLICATE_CURRENT_INPUT:'+str({k:len(v) for k,v in packets[tick].items()})+';clock='+str(clocks[tick]))
            image,info,cloud,det = (packets[tick][k][0] for k in REQUIRED)
            for msg,name in ((image,'camera_front_optical'),(info,'camera_front_optical'),(cloud,'lidar_top'),(det,'camera_front_optical')):
                header(msg,name,ego)
            if det.tick!=tick:
                raise ValueError('DETECTION_TICK_MISMATCH')
            at = Time(nanoseconds=stamp)
            li=buffer.lookup_transform('base_link','lidar_top',at).transform
            op=buffer.lookup_transform('camera_front_optical','base_link',at).transform
            boxes=tuple(Detection(d.class_name,d.score,d.x_min,d.y_min,d.x_max,d.y_max) for d in det.detections)
            report,points=audit_geometry(boxes,xyz_points(cloud,maximum),camera_model(info,image),
                transform('lidar_top','base_link',li.translation,li.rotation),
                transform('base_link','camera_front_optical',op.translation,op.rotation),
                transform('base_link','map',ego.pose.position,ego.pose.orientation),
                Plane((0.,0.,1.),-ground_z),distance,position,margin)
            frame.update(status='audited',geometry=report)
            with (output/f'{tick}_points.csv').open('x',newline='') as stream:
                writer=csv.DictWriter(stream,fieldnames=['u','v','depth_optical','x_base','y_base','z_base','range_base','owners'])
                writer.writeheader();writer.writerows(dict(p,owners=json.dumps(p['owners'])) for p in points)
            if images:
                overlay(image,report,points,output/f'{tick}_overlay.svg')
        except OSError:
            # Output/disk errors are audit failures, not sensor evidence.
            raise
        except Exception as error:
            frame.update(status='invalid_input',error=type(error).__name__+':'+str(error))
        frames.append(frame)
    if hashes != {p.name:digest(p) for p in files} or capture_hash!=digest(capture) or geometry_hashes!={n:digest(ROOT/n) for n in GEOMETRY_SOURCES}:
        raise ValueError('INPUT_CHANGED_DURING_AUDIT')
    result=dict(schema='troy.raw.support.audit.v1',status='audited' if all(f['status']=='audited' for f in frames) else 'incomplete',
        frames=frames,bag_sha256=hashes,capture_sha256=capture_hash,capture_head=manifest['head'],capture_run_id=manifest.get('run_id'),
        capture_model_sha256=manifest.get('model_sha256'),
        geometry_source_sha256=geometry_hashes,tool_source_sha256=tool_hashes,
        synthetic_inputs=synthetic,new_CARLA_runs=0,new_control_replays=0,
        assumptions='Pinned config and explicit flat ground/feet margin model. Live Fusion context parameters were not fully captured; conditional geometry only.',
        qualification='Offline raw support extraction; reads no GT and publishes no ROS/control. Header alignment does not prove hardware synchronization. No tracker/Risk/rule_risk recomputation, off-path certificate, driving success, or real-time latency claim.',
        point_legend='cyan=exclusive box support; yellow=shared/excluded support; gray=post-filter points outside boxes. CSV retains all post-filter projections.')
    (output/'summary.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    return result


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--bag',required=True,type=Path);p.add_argument('--capture',required=True,type=Path)
    p.add_argument('--ticks',required=True,help='1 to 16 comma-separated exact ticks')
    p.add_argument('--output',required=True,type=Path);p.add_argument('--images',action='store_true')
    p.add_argument('--synthetic-fixture',action='store_true');p.add_argument('--feet-margin-px',type=float,default=2.)
    p.add_argument('--ground-z',type=float,default=0.)
    a=p.parse_args()
    result=audit_bag(a.bag,a.capture,[int(t) for t in a.ticks.split(',')],a.output,
        synthetic=a.synthetic_fixture,margin=a.feet_margin_px,ground_z=a.ground_z,images=a.images)
    print('RAW_SUPPORT_AUDIT',result['status'],a.output/'summary.json')
    return 0 if result['status']=='audited' else 2


if __name__=='__main__':
    raise SystemExit(main())
