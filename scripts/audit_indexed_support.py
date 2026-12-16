#!/usr/bin/env python3
"""Audit exact sensor CDR already extracted from a hash-verified original bag.

This avoids another full MCAP copy/scan. The cache is immutable and hash-bound;
GT and old Fusion/Risk/control outputs are not read. Geometry remains conditional.
"""
import argparse
import csv
import importlib.util
import json
from pathlib import Path
import sqlite3
import sys

from replay_recorded_recovery import digest, ns


def run(args):
    if args.output.exists():raise ValueError('OUTPUT_EXISTS')
    target=args.output.resolve()
    if (target.is_relative_to(args.capture.parent.resolve())
            or args.index.resolve().is_relative_to(target) or args.capture.resolve().is_relative_to(target)):
        raise ValueError('OUTPUT_MUST_BE_SEPARATE_FROM_ORIGINALS')
    if not 1<=len(args.ticks)<=16 or len(set(args.ticks))!=len(args.ticks):
        raise ValueError('SELECT_1_TO_16_UNIQUE_TICKS')
    manifest_path=args.index.with_suffix('.manifest.json')
    manifest=json.loads(manifest_path.read_text());capture=json.loads(args.capture.read_text())
    if (manifest['schema']!='troy.policy-input-index.v1' or digest(args.index)!=manifest['index_sha256']
            or set(manifest['bag_sha256'].values())!=set(capture['bag_sha256'].values())):
        raise ValueError('ORIGINAL_INDEX_BINDING_MISMATCH')
    spec=importlib.util.spec_from_file_location('pinned_support_audit',args.audit_source/'scripts/audit_fusion_support_bag.py')
    audit=importlib.util.module_from_spec(spec);spec.loader.exec_module(audit)
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    from rclpy.time import Time
    from tf2_ros import Buffer
    from pp_tracking.fusion_ros_adapter import header, transform, camera_model, xyz_points
    from pp_tracking.fusion_distance_core import Detection,Plane
    _,distance,position,maximum=audit.policies(args.capture)
    db=sqlite3.connect(args.index.resolve().as_uri()+'?mode=ro',uri=True)
    buffer=Buffer()
    for topic in ('/tf_static',):
        for kind,cdr in db.execute('select kind,data from inputs where topic=? order by id',(topic,)):
            msg=deserialize_message(cdr,get_message(kind))
            for tf in msg.transforms:
                transform(tf.child_frame_id,tf.header.frame_id,tf.transform.translation,tf.transform.rotation)
                buffer.set_transform_static(tf,'original_sensor_audit')
    args.output.mkdir(parents=True);frames=[]
    try:
        for tick in args.ticks:
            ego_rows=list(db.execute("select kind,data from inputs where topic='/ego/state' and tick=?",(tick,)))
            if len(ego_rows)!=1:raise ValueError('EGO_NOT_UNIQUE')
            ego=deserialize_message(ego_rows[0][1],get_message(ego_rows[0][0]));stamp=ns(ego.header.stamp)
            packet={}
            for topic in audit.REQUIRED:
                rows=list(db.execute('select kind,data from inputs where topic=? and stamp_ns=?',(topic,stamp)))
                if len(rows)!=1:raise ValueError('SENSOR_NOT_UNIQUE:'+topic)
                packet[topic]=deserialize_message(rows[0][1],get_message(rows[0][0]))
            for topic,frame in ((audit.IMAGE,'camera_front_optical'),(audit.INFO,'camera_front_optical'),
                                (audit.POINTS,'lidar_top'),(audit.DETECTIONS,'camera_front_optical')):
                header(packet[topic],frame,ego)
            header(ego,'map',ego)
            if packet[audit.DETECTIONS].tick!=tick:raise ValueError('DETECTION_TICK_MISMATCH')
            at=Time.from_msg(ego.header.stamp)
            li=buffer.lookup_transform('base_link','lidar_top',at).transform
            op=buffer.lookup_transform('camera_front_optical','base_link',at).transform
            image=packet[audit.IMAGE];cam=camera_model(packet[audit.INFO],image)
            points=xyz_points(packet[audit.POINTS],maximum)
            boxes=tuple(Detection(d.class_name,d.score,d.x_min,d.y_min,d.x_max,d.y_max)
                        for d in packet[audit.DETECTIONS].detections)
            lidar=transform('lidar_top','base_link',li.translation,li.rotation)
            optical=transform('base_link','camera_front_optical',op.translation,op.rotation)
            map_tf=transform('base_link','map',ego.pose.position,ego.pose.orientation)
            geometry,projected=audit.audit_geometry(boxes,points,cam,lidar,optical,map_tf,Plane((0.,0.,1.),0.),
                                                   distance,position,2.)
            # Measured residuals under the same declared plane; not a certified
            # road estimator, occupancy/free-space claim or online GT input.
            residuals=sorted(p[2] for p in map(lidar.apply,points)
                             if 3<=p[0]<=20 and abs(p[1])<=3 and -.5<=p[2]<=.5)
            frame=dict(tick=tick,stamp_ns=stamp,ego_s=ego.route_s,ego_speed=ego.speed,geometry=geometry,
                ground_plane_check=dict(selection='base x 3..20m, abs(y)<=3m, abs(z)<=.5m',
                    points=len(residuals),minimum=min(residuals) if residuals else None,
                    median=residuals[len(residuals)//2] if residuals else None,
                    maximum=max(residuals) if residuals else None))
            frames.append(frame)
            audit.overlay(image,geometry,projected,args.output/(str(tick)+'_overlay.svg'))
            if projected:
                with (args.output/(str(tick)+'_points.csv')).open('w',newline='') as stream:
                    writer=csv.DictWriter(stream,fieldnames=list(projected[0]));writer.writeheader();writer.writerows(projected)
    finally:db.close()
    result=dict(status='audited_not_scenario_pass',frames=frames,input_index_sha256=manifest['index_sha256'],
        bag_sha256=manifest['bag_sha256'],capture_sha256=digest(args.capture),
        geometry_source=str(args.audit_source),GT_used=False,new_CARLA_runs=0,
        qualification='Original sensor snapshots under declared ground z=0 / feet margin=2. Not an off-path certificate.')
    (args.output/'summary.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    print(json.dumps(dict(status=result['status'],ticks=args.ticks)))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ('index','capture','audit-source','output'):parser.add_argument('--'+name,type=Path,required=True)
    parser.add_argument('--ticks',type=int,nargs='+',required=True)
    run(parser.parse_args())
