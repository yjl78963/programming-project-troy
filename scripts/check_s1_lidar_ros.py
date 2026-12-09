#!/usr/bin/env python3
"""Exercise S1 projection/stop evidence with actual ROS nodes and synthetic clouds."""
import argparse
from copy import deepcopy
import json
from pathlib import Path
import struct
import numpy as np
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as RoutePath
from pp_msgs.msg import EgoState
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2, PointField
from check_occlusion_trials_ros import LidarHarness


def set_route(h, points):
    route=RoutePath()
    route.header.frame_id='map';route.header.stamp.sec=100
    for x,y in points:
        pose=PoseStamped(header=deepcopy(route.header))
        pose.pose.position.x=float(x);pose.pose.position.y=float(y);pose.pose.orientation.w=1.
        route.poses.append(pose)
    h.route_pub.publish(route);h.flush(.04)


def step(h,tick,x,y,s,points=None):
    ego=EgoState(tick=tick,speed=0.,route_s=float(s))
    ego.header.frame_id='map';ego.header.stamp.sec=100;ego.header.stamp.nanosec=tick*50_000_000
    ego.pose.position.x=float(x);ego.pose.position.y=float(y);ego.pose.orientation.w=1.
    h.clock_pub.publish(Clock(clock=deepcopy(ego.header.stamp)))
    h.spin(lambda:h.node.get_clock().now().nanoseconds==h.node.stamp_ns(ego))
    if points is not None:
        msg=PointCloud2(header=deepcopy(ego.header),height=1,width=len(points),
            point_step=12,row_step=len(points)*12)
        msg.header.frame_id='lidar_top'
        msg.fields=[PointField(name=n,offset=i*4,datatype=7,count=1) for i,n in enumerate(('x','y','z'))]
        msg.data=b''.join(struct.pack('<fff',px-x,py-y,pz-1.6) for px,py,pz in points)
        h.cloud_pub.publish(msg)
    h.ego_pub.publish(ego);h.flush(.06)
    current=[m for m in h.requests if m.tick==tick]
    assert len(current)==1, (tick,len(current))
    status=[{v.key:v.value for v in s.values} for m in h.statuses for s in m.status
            if any(v.key=='tick' and v.value==str(tick) for v in s.values)]
    publication=[s for s in status if s.get('event')=='ZONE_PUBLISHED']
    assert len(publication)==1
    return current[0],publication[0]


def run():
    cases=[]
    h=LidarHarness()
    try:
        set_route(h,[(0,0),(10,0),(10,10)])
        for tick in range(1,6):
            request,status=step(h,tick,11,-1,10,[(31.,7.,2.)])
        assert request.speed>0. and request.reason.startswith('lidar:')
        assert 'EGO_ROUTE_MISMATCH' not in str(status)
        assert float(status['distance_to_route_end_m'])==10.
        cases.append(dict(name='internal_vertex_matches_bridge_route_s',status='passed',publication=status))
    finally:h.close()
    h=LidarHarness()
    try:
        set_route(h,[(0,0),(100,0)])
        points=[(x,y,z) for x in np.arange(104.,110.01,.25)
                for y in (-1.,-1.2) for z in (.4,2.)]
        for tick in range(1,6):
            request,status=step(h,tick,98,0,98,points)
        assert request.speed==0. and request.reason=='LIDAR_CORRIDOR_BLOCKED'
        assert float(status['distance_to_route_end_m'])==2.
        request,status=step(h,6,102,0,102,points)
        assert request.speed==0. and request.reason=='LIDAR_CORRIDOR_BLOCKED'
        assert float(status['distance_to_route_end_m'])==-2.
        assert all(c['lateral_gap']==0. for c in json.loads(status['candidates']))
        cases.append(dict(name='real_corridor_blocker_beyond_route_end_still_stops',
                          status='passed',publication=status))
        request,status=step(h,7,102,0,102)
        assert request.speed==0. and request.reason=='LIDAR_CORRIDOR_BLOCKED'
        assert status['zone_source']=='PREVIOUS_CONFIRMED'
        assert int(status['confirmed_age_ticks'])>=1
        cases.append(dict(name='late_or_missing_cloud_preserves_confirmed_blocker',
                          status='passed',publication=status))
    finally:h.close()
    h=LidarHarness(tf=False)
    try:
        request,status=step(h,1,30,0,30,[(50.,-1.,2.)])
        assert request.speed==0. and request.reason=='LIDAR_UNKNOWN_STOP'
        cases.append(dict(name='missing_TF_remains_unknown_stop',status='passed',publication=status))
    finally:h.close()
    return dict(status='passed',actual_ROS_nodes=True,synthetic_inputs=True,
                CARLA_closed_loop_run=False,cases=cases)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',required=True,type=Path);a=p.parse_args()
    if a.output.exists():raise ValueError('OUTPUT_EXISTS')
    result=run();a.output.parent.mkdir(parents=True,exist_ok=True)
    a.output.write_text(json.dumps(result,indent=2)+'\n')
    print('S1_LIDAR_ROS',len(result['cases']),'passed')
