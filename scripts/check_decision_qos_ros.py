#!/usr/bin/env python3
"""Inspect live production endpoints and exercise delivery after depth-five selection."""
import argparse
import json
from pathlib import Path
from rclpy.qos import ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
import check_presentation_ros as P


def inspect(h, nodes):
    report=[]
    for node in nodes:
        for direction, endpoints in (('publisher',node.publishers),('subscription',node.subscriptions)):
            for endpoint in endpoints:
                topic=endpoint.topic_name; qos=endpoint.qos_profile
                decision=topic.startswith(('/planning/','/control/','/system/')) or topic in (
                    '/perception/objects','/perception/fusion_status','/ego/state','/perception/detections')
                sensor=topic in ('/ego/camera/front/image_raw','/ego/camera/front/camera_info','/ego/lidar/points')
                if not (decision or sensor):continue
                if decision:
                    assert qos.reliability==ReliabilityPolicy.RELIABLE, (node.get_name(),topic)
                    assert qos.history==HistoryPolicy.KEEP_LAST and qos.depth==5, (node.get_name(),topic,qos.depth)
                if sensor:assert qos.reliability==ReliabilityPolicy.BEST_EFFORT, (node.get_name(),topic)
                graph=(h.probe.get_publishers_info_by_topic(topic) if direction=='publisher' else
                       h.probe.get_subscriptions_info_by_topic(topic))
                live=[e for e in graph if e.node_name==node.get_name()]
                assert any(e.qos_profile.reliability==qos.reliability
                           and e.qos_profile.depth in (0,qos.depth) for e in live), (
                               'Live graph does not match actual endpoint',node.get_name(),topic,
                               [(e.qos_profile.depth,e.qos_profile.reliability.name) for e in live])
                report.append(dict(node=node.get_name(),direction=direction,topic=topic,depth=qos.depth,
                                   reliability=qos.reliability.name,live_graph_reliability_verified=True,
                                   discovered_depths=[e.qos_profile.depth for e in live],
                                   depth_evidence='local rclpy endpoint; remote depth=0 is unspecified by this RMW'))
    return report


def run():
    rows=[];cases=[]
    h=P.RiskHarness()
    try:
        h.ready();target=h.step(5,[P.R.person(x=33.,y=0.)],speed=3.)
        assert target.speed==0. and target.emergency
        rows.extend(inspect(h,[h.risk,h.zone,h.monitor,h.supervisor]))
        cases.append('Risk/Zone/Health/Supervisor normal and urgent delivery')
    finally:h.close()
    # Importing this harness selects the AEB method for its own Supervisor.
    import check_p0_aeb_ros as A
    h=A.Harness()
    try:
        h.ready();target,_=h.step(5,speed=5.,people=[(7.3,0.,0.,0.,2)])
        assert target.speed==0. and target.emergency
        rows.extend(inspect(h,[h.aeb,h.zone,h.monitor,h.supervisor]))
        cases.append('AEB/Zone/Health/Supervisor TTC delivery')
    finally:h.close()
    h=P.FusionHarness()
    try:
        h.send(1,before=True);h.status(1)
        h.send(2,10.2);assert h.output(2).objects
        rows.extend(inspect(h,[h.node]));cases.append('Fusion objects/status delivery')
    finally:h.close()
    from check_occlusion_trials_ros import LidarHarness
    h=LidarHarness()
    try:
        for tick in range(1,6):h.step(tick)
        assert h.infos[-1].occlusions
        rows.extend(inspect(h,[h.node]));cases.append('LiDAR ZoneInfo delivery')
    finally:h.close()
    assert rows
    return dict(status='passed',endpoints=rows,delivery_cases=cases,synthetic_inputs=True,
                actual_ROS_graph=True,sensor_qos_preserved=True,CARLA_closed_loop_run=False)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    result=run();a.output.parent.mkdir(parents=True,exist_ok=True)
    a.output.write_text(json.dumps(result,indent=2)+'\n')
