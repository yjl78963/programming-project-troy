#!/usr/bin/env python3
"""Compare fixed-width road-edge and adjacent-lane sensor ROIs on recorded clouds."""
import argparse
from dataclasses import asdict
import json
from pathlib import Path
from mcap.reader import NonSeekingReader
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from pp_planning.lidar_occluder_core import LidarOccluders
from pp_planning import lidar_occluder_core
from pp_planning.lidar_zone_trial import LidarZoneInfoManager
from pp_planning.zone_info_node import route_points
from pp_tracking.fusion_ros_adapter import transform
from replay_recorded_recovery import ns, digest


def audit(path, count, allow_partial=False):
    incomplete=path.suffix=='.partial'
    if incomplete and not allow_partial:raise ValueError('INCOMPLETE_DOWNLOAD')
    before=digest(path) if not incomplete else None
    route=static=None
    egos={};clouds={};classes={};rows=[]
    detectors={name:LidarOccluders(left_lanes=0,right_lanes=1,recovery=True,
        adjacent_lane_band=name!='road_edge_baseline')
        for name in ('road_edge_baseline','adjacent_lane_experiment')}
    topics={'/map/route','/tf_static','/ego/state','/ego/lidar/points'}
    with path.open('rb') as stream:
        for schema,channel,record in NonSeekingReader(stream).iter_messages(topics=topics,log_time_order=False):
            if schema.name not in classes:classes[schema.name]=get_message(schema.name)
            msg=deserialize_message(record.data,classes[schema.name])
            if channel.topic=='/map/route':route=route_points(msg)
            elif channel.topic=='/tf_static':
                for t in msg.transforms:
                    if (t.header.frame_id,t.child_frame_id)==('base_link','lidar_top'):
                        static=transform('lidar_top','base_link',t.transform.translation,t.transform.rotation)
            elif channel.topic=='/ego/state':egos[ns(msg.header.stamp)]=msg
            else:clouds[ns(msg.header.stamp)]=msg
            if route is None or static is None:continue
            for stamp in sorted(egos.keys() & clouds.keys()):
                ego=egos.pop(stamp);cloud=clouds.pop(stamp)
                row=dict(tick=int(ego.tick),stamp_ns=stamp,ego_s=float(ego.route_s),speed=float(ego.speed))
                for name,detector in detectors.items():
                    value=LidarZoneInfoManager.calculate(detector,ego,cloud,route,static,
                        transform('base_link','map',ego.pose.position,ego.pose.orientation))
                    if value['error']:raise ValueError(value['error'])
                    row[name]={k:([asdict(c) for c in v] if k in ('candidates','provisional_candidates') else v)
                               for k,v in value['result'].items()}
                rows.append(row)
                if len(rows)>=count:
                    if not incomplete and digest(path)!=before:raise ValueError('SOURCE_CHANGED')
                    return dict(source=str(path),source_sha256=before,partial_prefix_only=incomplete,
                        source_core_sha256=digest(Path(lidar_occluder_core.__file__)),
                        evidence='Actual sensor/ego/route/TF replay; fixed recorded ego path. No GT used; no CARLA counterfactual safety result.',
                        frames=rows)
    raise ValueError('INSUFFICIENT_RECORDED_FRAMES')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--bag',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--frames',type=int,default=240);p.add_argument('--allow-partial',action='store_true')
    a=p.parse_args()
    result=audit(a.bag,a.frames,a.allow_partial)
    with a.output.open('x') as stream:json.dump(result,stream,indent=2)
    for name in ('road_edge_baseline','adjacent_lane_experiment'):
        first=next((r['tick'] for r in result['frames'] if r[name]['candidates']),None)
        print(name,'first_confirmed_tick',first)
