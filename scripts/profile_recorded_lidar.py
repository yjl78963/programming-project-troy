#!/usr/bin/env python3
"""Profile selected real clouds through the actual LiDAR calculation, no CARLA."""
import argparse
from dataclasses import asdict
import cProfile
import importlib.util
import json
from pathlib import Path
import pstats
import sys
import time
from replay_recorded_recovery import records, source_files, ns, digest

def run(bag,output,ticks,reference=None):
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    from pp_planning import lidar_occluder_core as current
    from pp_planning.lidar_zone_trial import LidarZoneInfoManager
    from pp_planning.zone_info_node import route_points
    from pp_tracking.fusion_ros_adapter import transform
    if output.exists():raise ValueError('OUTPUT_EXISTS')
    files=source_files(bag);before={str(p):digest(p) for p in files}
    egos={};clouds={};route=None;static=None;classes={}
    for topic,kind,data,_ in records(files,{'/ego/state','/ego/lidar/points','/map/route','/tf_static'}):
        if kind not in classes:classes[kind]=get_message(kind)
        msg=deserialize_message(data,classes[kind])
        if topic=='/ego/state' and (ticks is None or int(msg.tick) in ticks):egos[ns(msg.header.stamp)]=msg
        elif topic=='/ego/lidar/points':clouds[ns(msg.header.stamp)]=msg
        elif topic=='/map/route':
            points=route_points(msg)
            if route is not None and points!=route:raise ValueError('MULTIPLE_ROUTE_GEOMETRIES')
            route=points
        elif topic=='/tf_static':
            for t in msg.transforms:
                if (t.header.frame_id,t.child_frame_id)==('base_link','lidar_top'):
                    static=transform('lidar_top','base_link',t.transform.translation,t.transform.rotation)
    if ticks is None:ticks=sorted(int(e.tick) for e in egos.values())
    if route is None or static is None or {int(e.tick) for e in egos.values()}!=set(ticks):
        raise ValueError('PROFILE_INPUTS_MISSING')
    selected=[(ego,clouds[stamp]) for stamp,ego in sorted(egos.items()) if stamp in clouds]
    if len(selected)!=len(ticks):raise ValueError('PROFILE_CLOUD_MISSING')
    snapshots=[];measurements=[]
    def exercise(core,label):
        detector=core.LidarOccluders(recovery=True)
        results=[]
        for ego,cloud in selected:
            to_map=transform('base_link','map',ego.pose.position,ego.pose.orientation)
            started=time.perf_counter_ns();cpu=time.thread_time_ns()
            value=LidarZoneInfoManager.calculate(detector,ego,cloud,route,static,to_map)
            elapsed=time.perf_counter_ns()-started
            measurements.append(dict(version=label,tick=int(ego.tick),wall_ms=elapsed/1e6,
                                     thread_cpu_ms=(time.thread_time_ns()-cpu)/1e6))
            if value['error']:raise ValueError(value['error'])
            r=value['result'];results.append({k:([asdict(c) for c in v] if k in ('candidates','provisional_candidates') else v)
                                            for k,v in r.items()})
        return results
    baseline=None
    if reference:
        spec=importlib.util.spec_from_file_location('pp_planning._lidar_profile_reference',reference)
        baseline=importlib.util.module_from_spec(spec);sys.modules[spec.name]=baseline;spec.loader.exec_module(baseline)
        # calculate() receives the detector, whose update() resolves its module's helpers.
        snapshots=exercise(baseline,'reference')
    profiler=cProfile.Profile();profiler.enable();observed=exercise(current,'current');profiler.disable()
    equivalent=snapshots==observed if reference else None
    if equivalent is False:raise ValueError('LIDAR_OUTPUT_CHANGED')
    stats=pstats.Stats(profiler)
    hottest=sorted(stats.stats.items(),key=lambda item:item[1][3],reverse=True)[:25]
    report=dict(status='passed',scope='Selected recorded clouds through current calculate(); discontinuous ticks reset stationarity. Not complete-route timing or CARLA motion.',
        source_sha256=before,reference_sha256=digest(reference) if reference else None,
        current_core_sha256=digest(Path(current.__file__)),ticks=ticks,outputs_identical=equivalent,
        measurements=measurements,
        cumulative_profile=[dict(file=k[0],line=k[1],function=k[2],calls=v[1],own_s=v[2],cumulative_s=v[3]) for k,v in hottest])
    if before!={str(p):digest(p) for p in files}:raise ValueError('SOURCE_CHANGED')
    output.parent.mkdir(parents=True,exist_ok=True);output.write_text(json.dumps(report,indent=2)+'\n')
    print('LIDAR_PROFILE',len(selected),equivalent)

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--bag',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True);p.add_argument('--reference',type=Path)
    p.add_argument('--ticks',type=int,nargs='+',default=[1054,1055,1056,1057,1115,1116,1117,1253,1254,1255,1256,1257])
    p.add_argument('--all',action='store_true',help='Compare full contiguous recorded detector history')
    a=p.parse_args();run(a.bag,a.output,None if a.all else a.ticks,a.reference)
