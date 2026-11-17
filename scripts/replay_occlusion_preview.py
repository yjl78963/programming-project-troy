#!/usr/bin/env python3
"""Replay an original bag through two real Risk nodes, with measured sensor health.

This is a Risk-stage audit: recorded ZoneInfo/ObjectArray are its input boundary.
It neither reruns LiDAR/Fusion nor changes the recorded ego trajectory.
"""
import argparse
from collections import Counter
import csv
import hashlib
import json
import os
from pathlib import Path
import sqlite3
import subprocess
import sys
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from pp_msgs.msg import EgoState, ObjectArray, SensorHealth, SpeedRequest, ZoneInfo, ZoneMap
from nav_msgs.msg import Path as Route
from sensor_msgs.msg import Image, PointCloud2
from rosgraph_msgs.msg import Clock
from diagnostic_msgs.msg import DiagnosticArray
from pp_planning.presentation_creep_risk import PresentationCreepRisk
from pp_safety.health_node import HealthMonitor
import yaml

TOPICS = {'/clock':Clock, '/ego/state':EgoState, '/map/route':Route,
          '/map/zones':ZoneMap, '/planning/zone_info':ZoneInfo,
          '/perception/objects':ObjectArray, '/ego/camera/front/image_raw':Image,
          '/ego/lidar/points':PointCloud2}


def run(bag, output, rate, synchronized=False, distance_tolerance=0.):
    root = Path.cwd()
    if output.resolve().is_relative_to(bag.resolve()):
        raise ValueError('Audit output must be outside the original bag')
    output.mkdir(parents=True, exist_ok=False)
    metadata = yaml.safe_load((bag/'metadata.yaml').read_text())['rosbag2_bagfile_information']
    expected = {x['topic_metadata']['name']:x['message_count'] for x in metadata['topics_with_message_count']
                if x['topic_metadata']['name'] in TOPICS}
    if set(expected) != set(TOPICS): raise ValueError('Missing original Risk-stage inputs')
    rclpy.init(args=[])
    executor = SingleThreadedExecutor()
    health = HealthMonitor(parameter_overrides=[Parameter('use_sim_time',value=True)])
    nodes = [health]
    received = Counter(); egos = {}; zone_counts = Counter(); object_counts = Counter()
    health_by_tick = {}; zones = {}; requests = {k:{} for k in ('baseline','preview')}; statuses = {k:{} for k in requests}
    for label, distance in (('baseline',0.),('preview',40.)):
        node = PresentationCreepRisk(cli_args=['--ros-args', '-r', '__node:=risk_'+label,
            '-r', '/planning/speed_requests:=/audit/'+label+'/requests',
            '-r', '/planning/risk:=/audit/'+label+'/risk',
            '-r', '/planning/risk_status:=/audit/'+label+'/status'], parameter_overrides=[
                Parameter('use_sim_time',value=True),
                Parameter('zone_config',value=str(root/'src/pp_bringup/config/zone_manager.yaml')),
                Parameter('occlusion_creep_speed',value=1.),
                Parameter('occlusion_preview_distance',value=distance),
                Parameter('occlusion_distance_tolerance',value=distance_tolerance if label=='preview' else 0.),
                Parameter('ego_speed_negative_tolerance',value=.2)])
        nodes.append(node)
    probe = rclpy.create_node('preview_bag_probe');nodes.append(probe)
    q=QoSProfile(depth=50,reliability=ReliabilityPolicy.RELIABLE)
    def receive(topic, msg):
        received[topic] += 1
        if topic=='/ego/state':egos[msg.tick]=msg
        elif topic=='/planning/zone_info':
            zone_counts[msg.tick]+=1;zones[msg.tick]=msg
        elif topic=='/perception/objects':object_counts[msg.tick]+=1
    for topic, kind in TOPICS.items():
        qos = QoSProfile(depth=50,reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL if topic in ('/map/route','/map/zones') else DurabilityPolicy.VOLATILE)
        probe.create_subscription(kind,topic,lambda m,t=topic:receive(t,m),qos)
    probe.create_subscription(SensorHealth,'/system/health',lambda m:health_by_tick.setdefault(m.tick,m),q)
    for label in requests:
        def request(m, label=label): requests[label].setdefault(m.tick,[]).append(m)
        def status(m, label=label):
            for s in m.status:
                values={v.key:v.value for v in s.values}
                if 'tick' in values:statuses[label][int(values['tick'])]=dict(reason=s.message,**values)
        probe.create_subscription(SpeedRequest,'/audit/'+label+'/requests',request,q)
        probe.create_subscription(DiagnosticArray,'/audit/'+label+'/status',status,q)
    for n in nodes:executor.add_node(n)
    def spin(seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:executor.spin_once(timeout_sec=.005)
    spin(.5)
    if probe.count_publishers('/ego/state') or probe.count_publishers('/clock'):
        raise RuntimeError('Other publisher in audit domain')
    command=['ros2','bag','play',str(bag),'--rate',str(rate),'--delay','1',
             '--disable-keyboard-controls','--topics',*TOPICS]
    (output/'command.json').write_text(json.dumps(dict(invocation=sys.argv,
        native_player_command=None if synchronized else command),indent=2)+'\n')
    process=None
    index=None
    try:
        if synchronized:
            # Original serialized messages, grouped by their original header stamp.
            # This changes delivery order only; it creates no health/objects/clock payload.
            import rosbag2_py
            from rclpy.serialization import deserialize_message
            reader=rosbag2_py.SequentialReader()
            reader.open(rosbag2_py.StorageOptions(uri=str(bag),storage_id=metadata['storage_identifier']),
                        rosbag2_py.ConverterOptions('cdr','cdr'))
            reader.set_filter(rosbag2_py.StorageFilter(topics=list(TOPICS)))
            index=sqlite3.connect(output/'original_inputs.sqlite3')
            index.execute('create table inputs(topic text, stamp integer, tick integer, data blob)')
            while reader.has_next():
                topic,data,_=reader.read_next();msg=deserialize_message(data,TOPICS[topic])
                h=msg.clock if topic=='/clock' else msg.header.stamp
                index.execute('insert into inputs values(?,?,?,?)',
                    (topic,h.sec*10**9+h.nanosec,int(msg.tick) if hasattr(msg,'tick') else None,data))
            index.execute('create index frames on inputs(topic,stamp)');index.commit()
            pubs={}
            for topic,kind in TOPICS.items():
                qos=QoSProfile(depth=50,reliability=ReliabilityPolicy.RELIABLE,
                    durability=DurabilityPolicy.TRANSIENT_LOCAL if topic in ('/map/route','/map/zones') else DurabilityPolicy.VOLATILE)
                pubs[topic]=probe.create_publisher(kind,topic,qos)
            spin(.5)
            for topic in ('/map/route','/map/zones'):
                for (data,) in index.execute('select data from inputs where topic=?',(topic,)):
                    pubs[topic].publish(data)
            spin(.1)
            def until(predicate, seconds=1.):
                deadline=time.monotonic()+seconds
                while not predicate():
                    executor.spin_once(timeout_sec=.002)
                    if time.monotonic()>deadline:raise TimeoutError('Synchronized original frame not ready')
            for count,(stamp,tick,data) in enumerate(index.execute("select stamp,tick,data from inputs where topic='/ego/state' order by stamp"),1):
                clocks=list(index.execute("select data from inputs where topic='/clock' and stamp=?",(stamp,)))
                if len(clocks)!=1:raise ValueError('Original clock does not match ego')
                pubs['/clock'].publish(clocks[0][0])
                until(lambda:all(n.get_clock().now().nanoseconds==stamp for n in nodes[:3]))
                for topic in ('/planning/zone_info','/perception/objects','/ego/camera/front/image_raw','/ego/lidar/points'):
                    messages=list(index.execute('select data from inputs where topic=? and stamp=?',(topic,stamp)))
                    if len(messages)!=1:raise ValueError('Missing or duplicate original input: '+topic+':'+str(tick))
                    pubs[topic].publish(messages[0][0])
                until(lambda:all(tick in n.caches['zone'] and tick in n.caches['objects'] for n in nodes[1:3])
                    and all(stamp in h for h in health.raw.values()))
                pubs['/ego/state'].publish(data)
                until(lambda:all(tick in requests[k] for k in requests))
                if count%100==0:print('ORIGINAL_BAG_PROGRESS',count,flush=True)
            spin(.2)
            del reader
        else:
            with (output/'player.log').open('w') as log:
                process=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT)
                deadline=time.monotonic()+metadata['duration']['nanoseconds']/1e9/rate+45.
                while process.poll() is None:
                    executor.spin_once(timeout_sec=.005)
                    if time.monotonic()>deadline:raise TimeoutError('Original bag playback timeout')
                spin(.7)
        rows=[]
        for tick,ego in sorted(egos.items()):
            row=dict(tick=tick,stamp_ns=ego.header.stamp.sec*10**9+ego.header.stamp.nanosec,
                     ego_s=ego.route_s,ego_speed=ego.speed,zone_messages=zone_counts[tick],
                     objects_messages=object_counts[tick])
            h=health_by_tick.get(tick)
            row['healthy']=bool(h and h.ego_state_ok and all(s.ok for s in h.sensors))
            for label in requests:
                records=requests[label].get(tick,[]);row[label+'_messages']=len(records)
                row[label+'_speed']=records[-1].speed if records else None
                row[label+'_emergency']=records[-1].emergency if records else None
                row[label+'_reason']=records[-1].reason if records else None
                row[label+'_status']=statuses[label].get(tick,{}).get('reason')
                row[label+'_cap']=statuses[label].get(tick,{}).get('occlusion_current_cap')
            rows.append(row)
        pairs=[r for r in rows if r['baseline_messages']==r['preview_messages']==1]
        changed=[r for r in pairs if r['preview_speed']<r['baseline_speed']-1e-9]
        approach=[r for r in pairs if 38.<=r['ego_s']<=52.6]
        checks=dict(player_exit_zero=process is None or process.returncode==0,
            all_selected_original_topics_received=all(received[t]==n for t,n in expected.items()),
            all_ego_ticks_paired_once=len(pairs)==len(rows)==expected['/ego/state'],
            preview_observed=bool(changed),
            preview_never_raises_target=all(r['preview_speed']<=r['baseline_speed']+1e-9 for r in pairs),
            current_emergencies_preserved=all(r['preview_emergency']==r['baseline_emergency'] for r in pairs),
            approach_observed=bool(approach),
            all_sensor_health_observed=len(health_by_tick)==expected['/ego/state'])
        if distance_tolerance:
            rescued=[r for r in pairs if r['baseline_emergency'] and not r['preview_emergency']]
            checks.pop('preview_never_raises_target')
            checks.pop('current_emergencies_preserved')
            checks['ordinary_targets_not_raised']=all(r['preview_speed']<=r['baseline_speed']+1e-9 for r in pairs if not r['baseline_emergency'])
            checks['no_added_emergency']=all(not r['preview_emergency'] or r['baseline_emergency'] for r in pairs)
            checks['tolerance_effect_observed']=bool(rescued)
            checks['rescued_target_within_original_cap']=all(r['preview_speed']<=float(r['preview_cap'])+1e-9 for r in rescued)
            excess=[];budget_valid=True
            policy=nodes[2].braking
            for r in rescued:
                ego=egos[r['tick']]
                needed=ego.speed*policy.reaction_time+ego.speed*ego.speed/(2.*policy.a_brake)
                for c in zones[r['tick']].occlusions:
                    if c.cleared or ego.route_s-policy.rear_offset-policy.pass_margin>c.s_end:continue
                    point=c.s_start if c.lateral_gap==0 else c.s_end
                    budget=point-ego.route_s-policy.front_offset-policy.stop_margin
                    if c.lateral_gap>0:
                        budget=max(budget,nodes[2].creep_speed*policy.reaction_time+nodes[2].creep_speed**2/(2.*policy.a_brake))
                    over=max(0.,needed-budget);excess.append(over)
                    budget_valid=budget_valid and over<=(distance_tolerance if c.lateral_gap>0 else 0.)+1e-9
            checks['rescued_ticks_within_distance_budget']=budget_valid and bool(excess)
        else:
            rescued=[];excess=[]
        report=dict(status='passed'  if all(checks.values()) else 'failed',checks=checks,
            scope='Recorded Risk-stage inputs and measured Health; fixed ego trajectory; no CARLA counterfactual',
            expected=expected,received=dict(received),ego_ticks=len(rows),paired_ticks=len(pairs),
            preview_lower_target_ticks=len(changed),distance_tolerance=distance_tolerance,
            rescued_emergency_ticks=len(rescued),max_rescued_extra_stopping_distance=max(excess) if excess else None,
            first_lower_target_tick=changed[0]['tick'] if changed else None,
            first_lower_target_s=changed[0]['ego_s'] if changed else None,
            approach_emergency={label:sum(bool(r[label+'_emergency']) for r in approach) for label in requests},
            healthy_ticks=sum(r['healthy'] for r in rows),bag=str(bag),rate=None if synchronized else rate,
            delivery_mode='header_synchronized_original_CDR' if synchronized else 'native_ros2_bag_play',
            recorded_Risk_or_control_outputs_replayed=False,recorded_zone_and_objects_used_as_Risk_inputs=True,
            head=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),
            source_sha256={str(p.relative_to(root)):hashlib.sha256(p.read_bytes()).hexdigest()
                for p in (root/'src/pp_planning/pp_planning/occlusion_creep.py',
                          root/'src/pp_planning/pp_planning/presentation_creep_risk.py')},
            imports={label:str(sys.modules[type(nodes[i+1]).__module__].__file__) for i,label in enumerate(requests)})
        with (output/'ticks.csv').open('w',newline='') as f:
            writer=csv.DictWriter(f,fieldnames=list(rows[0]) if rows else ['tick'],lineterminator='\n');writer.writeheader();writer.writerows(rows)
        (output/'summary.json').write_text(json.dumps(report,indent=2)+'\n')
        print(json.dumps(report,indent=2),flush=True)
        return 0 if all(checks.values()) else 1
    finally:
        if index is not None:
            index.close()
            (output/'original_inputs.sqlite3').unlink()
        if process is not None and process.poll() is None:process.terminate();process.wait(timeout=10)
        executor.shutdown()
        for n in nodes:n.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--bag',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True);p.add_argument('--rate',type=float,default=5.)
    p.add_argument('--synchronized',action='store_true',help='Replay original CDR with a header-stamp barrier')
    p.add_argument('--distance-tolerance',type=float,default=0.)
    a=p.parse_args()
    if not 0<=a.distance_tolerance<=1.:p.error('distance-tolerance must be 0..1 m')
    if not 0<a.rate<=10.:p.error('rate must be >0 and <=10')
    raise SystemExit(run(a.bag,a.output,a.rate,a.synchronized,a.distance_tolerance))
