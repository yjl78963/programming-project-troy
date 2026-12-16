"""Capture-tool fixtures; no CARLA server or driving is executed."""
from copy import deepcopy
import gc
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import Mock,patch

from final_validation_core import SPAN,frame_metrics,hull,load_receipts,polygon_distance,sha,summarize
import run_final_carla_validation as capture
sys.path.insert(0,str(capture.ROOT/'src/pp_bridge'))


def box(x,y,ex=.5,ey=.5,angle=0.):
    return [[x+u*math.cos(angle)-v*math.sin(angle),
             y+u*math.sin(angle)+v*math.cos(angle),z]
            for u in (-ex,ex) for v in (-ey,ey) for z in (0.,1.)]


def rows():
    return [dict(tick=i+1,stamp_ns=1_000_000_000+i*50_000_000,route_s=float(i),
                 speed=0.,accel=0.,geometry_covered=True,processing_ns=25_000_000,
                 front_clearance_m=2.5,command_received=True) for i in range(21)]


def events(finish=True,collision=False):
    es=[dict(tick=1,stamp_ns=1_000_000_000,event='scenario_start')]
    if collision:
        es.append(dict(tick=18,stamp_ns=1_850_000_000,event='collision',actor_id=7))
    if finish:
        es.append(dict(tick=21,stamp_ns=2_000_000_000,event='route_finished'))
    return es


class GeometryEvidenceTests(unittest.TestCase):
    def test_front_edge_distance_is_not_center_distance(self):
        front=[[2.,-1.,0.],[2.,1.,0.],[2.,1.,1.],[2.,-1.,1.]]
        self.assertAlmostEqual(polygon_distance(front,box(5.,0.)),2.5)
        self.assertEqual(polygon_distance(front,box(2.,0.)),0.)

    def test_rotated_offaxis_box_uses_edges_and_corners(self):
        self.assertAlmostEqual(polygon_distance(box(0.,0.),box(4.,0.,angle=math.pi/4)),
                               3.5-math.sqrt(.5))
        self.assertAlmostEqual(polygon_distance(box(0.,0.),box(3.,4.)),math.sqrt(13))

    def test_touching_containment_and_nonfinite(self):
        self.assertEqual(polygon_distance(box(0.,0.),box(1.,0.)),0.)
        self.assertEqual(polygon_distance(box(0.,0.,2.,2.),box(0.,0.)),0.)
        with self.assertRaises(ValueError):
            hull([[float('nan'),0.,0.],[1.,0.,0.]])

    def test_missing_geometry_stays_unknown(self):
        values=frame_metrics(rows()[0],None)
        self.assertIsNone(values['front_clearance_m'])
        self.assertIsNone(values['processing_ns'])
        self.assertFalse(values['geometry_covered'])

    def test_receipt_timestamp_mismatch_rejected(self):
        with self.assertRaisesRegex(ValueError,'STAMP_MISMATCH'):
            frame_metrics(rows()[0],dict(tick=1,stamp_ns=42))

    def test_missing_finish_and_poststop_collision_not_hidden(self):
        report=summarize(rows(),events(False,True),{'zones':[]})
        self.assertFalse(report['route_finished'])
        self.assertIsNone(report['traversal_time_s'])
        self.assertTrue(report['collision_observed'])
        self.assertEqual(report['minimum_stop_front_clearance_m'],2.5)
        self.assertIsNone(report['scenario_passed'])
        self.assertIsNone(report['collision_log_complete'])

    def test_missing_one_receipt_prevents_aggregate_timing_clearance(self):
        rr=rows();rr[10].update(front_clearance_m=None,processing_ns=None,geometry_covered=False)
        report=summarize(rr,events(),{'zones':[]})
        self.assertIsNone(report['bridge_cycle_p95_ms'])
        self.assertIsNone(report['minimum_stop_front_clearance_m'])
        self.assertEqual(report['geometry_missing_ticks'],[11])

    def test_missing_start_duplicate_ego_and_orphan_event_rejected(self):
        for rr,es in ((rows(),events()[1:]),(rows()+[rows()[-1]],events()),
                      (rows(),events()+[dict(tick=99,stamp_ns=1,event='collision')])):
            with self.subTest(),self.assertRaises(ValueError):
                summarize(rr,es,{'zones':[]})

    def test_run_clock_role_and_duplicate_receipt_guards(self):
        header=dict(kind='metadata',schema='troy.bridge.evaluation.v1',run_id='r',pid=9,
            clock='time.monotonic_ns',span=SPAN,scenario_sha256='s',
            ego_role='ego_vehicle',synchronous_mode=True)
        frame=dict(kind='frame',run_id='r',pid=9,span=SPAN,tick=1,stamp_ns=1_000_000_000,
                   snapshot_ns=1_000_000_000,start_ns=100,end_ns=200)
        trailer=dict(kind='closed',run_id='r',frames=1)
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'receipts.jsonl'
            def write(rs):
                path.write_text('\n'.join(json.dumps(r) for r in rs)+'\n')
            write([header,frame,trailer])
            self.assertEqual(load_receipts(path,'r','s')[1][1]['end_ns'],200)
            for bad in ([header,frame], [header,frame,frame,dict(trailer,frames=2)],
                        [dict(header,run_id='other'),frame,trailer],
                        [header,dict(frame,pid=8),trailer],
                        [dict(header,ego_role='ego'),frame,trailer]):
                write(bad)
                with self.subTest(),self.assertRaises(ValueError):
                    load_receipts(path,'r','s')


class CaptureRunnerTests(unittest.TestCase):
    def args(self,*extra):
        return capture.parser().parse_args(['--case','s3_latest','--output','/tmp/never-created-capture',
            '--carla-root','/tmp/no-carla',*extra])

    def test_ros_cli_exit_code_propagates(self):
        code=capture.ROS2[2].replace('from ros2cli.cli import main;',
                                   'main = lambda: 7;')
        self.assertEqual(subprocess.run([sys.executable,'-c',code]).returncode,7)

    def test_plan_does_not_create_output_or_start_subprocess(self):
        with tempfile.TemporaryDirectory() as directory:
            out=Path(directory)/'not-created'
            with patch.object(capture.subprocess,'Popen',side_effect=AssertionError('started')):
                with patch('builtins.print'):
                    self.assertEqual(capture.run(self.args('--plan','--output',str(out))),0)
            self.assertFalse(out.exists())

    def test_custom_scenario_and_comparison_method(self):
        a=self.args('--case','custom','--scenario',str(capture.ROOT/'scenarios/s6_bus.yaml'),
                    '--method','aeb','--lane-width','4.0')
        scenario,_,launch,record=capture.commands(a)
        self.assertEqual(scenario.name,'s6_bus.yaml')
        self.assertIn('method:=aeb',launch)
        self.assertIn('/sim/fault',record)
        self.assertIn('/planning/aeb_status',record)
        self.assertIn('--qos-profile-overrides-path',record)

    def test_invalid_arguments_and_custom_missing_scenario(self):
        for extra in (('--creep-speed','nan'),('--realtime-rate','0'),
                      ('--domain','233'),('--case','custom')):
            with self.subTest(extra=extra),self.assertRaises(ValueError):
                capture.commands(self.args(*extra))

    def test_nested_ros_parameter_dump_and_mismatched_live_settings(self):
        a=self.args()
        b=dict(own={'cap_guard_taper':1.},scenario_file=str(capture.commands(a)[0]),
               controller='own',carla_pythonapi=str(a.carla_root.resolve()/'PythonAPI/carla'),
               wait_for_command=True,gt_visibility=True,realtime_rate=.1)
        dumped=dict(carla_bridge=capture.flatten_parameters(b),
            yolo_detector=dict(conf=.7,half=False,model='/fake/model.pt'),
            fusion_tracker=dict(use_sim_time=True),health_monitor=dict(use_sim_time=True),
            zone_manager=dict(python_switch_interval_ms=1.,ego_lateral_offset=0.,positive_clearance=True,occluder_source='lidar',lane_width=3.5,left_lanes=1,right_lanes=0),
            supervisor=dict(response_grace_recovery_ticks=5,method='proposed'),
            risk_evaluator=dict(occlusion_preview_distance=40.,
                occlusion_distance_tolerance=1.,occlusion_creep_speed=1.,ego_lateral_offset=0.,
                lane_width=3.5,left_lanes=1,right_lanes=0))
        self.assertEqual(dumped['carla_bridge']['own.cap_guard_taper'],1.)
        with patch.object(capture.Path,'is_file',return_value=True),patch.object(capture,'sha',return_value='c3'):
            self.assertTrue(capture.verify_parameters(dumped,a,True))
            dumped['zone_manager']['lane_width']=4.
            with self.assertRaisesRegex(RuntimeError,'LIVE_PARAMETERS_DIFFER'):
                capture.verify_parameters(dumped,a,True)

    def test_missing_fusion_health_or_rule_dump_cannot_verify_capture(self):
        a=self.args()
        self.assertIn('fusion_tracker',capture.required_parameter_nodes(a))
        self.assertIn('health_monitor',capture.required_parameter_nodes(a))
        self.assertIn('rule_detector',capture.required_parameter_nodes(a,['rule_stops:=true']))
        self.assertNotIn('rule_detector',capture.required_parameter_nodes(a,['rule_stops:=false']))
        self.assertFalse(capture.verify_parameters({},a,True))
        _,_,_,record=capture.commands(a)
        self.assertIn('/system/estop',record);self.assertIn('/system/reset',record)

    def test_stop_only_owns_created_process_group(self):
        process=Mock(pid=123456)
        process.poll.return_value=None
        with patch.object(capture.os,'killpg') as kill:
            capture.stop(process)
        kill.assert_called_once_with(123456,signal.SIGINT)
        process.wait.assert_called_once_with(timeout=20)


class SerializedBagTests(unittest.TestCase):
    def test_map_reference_and_reliable_person_IDs_use_real_CDR(self):
        from rclpy.serialization import serialize_message
        from nav_msgs.msg import Path as Route
        from geometry_msgs.msg import PoseStamped
        from pp_msgs.msg import EgoState,ObstacleArray,Obstacle,ObjectArray,Object
        from rosgraph_msgs.msg import Clock
        from evaluate_final_carla_capture import read_bag
        ego=EgoState(tick=1,route_s=1.)
        ego.header.frame_id='map';ego.header.stamp.sec=1;ego.pose.orientation.w=1.
        route=Route(header=deepcopy(ego.header))
        for x in (0.,100.):
            pose=PoseStamped(header=deepcopy(ego.header));pose.pose.position.x=x
            pose.pose.orientation.w=1.;route.poses.append(pose)
        obstacle=Obstacle(id=999);obstacle.pose.position.x=25.;obstacle.pose.position.y=-3.
        obstacle.pose.orientation.w=1.;obstacle.size.x=6.;obstacle.size.y=2.;obstacle.size.z=2.
        obstacles=ObstacleArray(header=deepcopy(ego.header),obstacles=[obstacle])
        unknown=Object(track_id=7,class_name='person',confidence=0.,num_points=0,age=2)
        known=Object(track_id=8,class_name='person',confidence=.9,num_points=6,age=3)
        messages=[('/map/route','nav_msgs/msg/Path',route),
            ('/map/static_obstacles','pp_msgs/msg/ObstacleArray',obstacles),
            ('/ego/state','pp_msgs/msg/EgoState',ego),
            ('/clock','rosgraph_msgs/msg/Clock',Clock(clock=deepcopy(ego.header.stamp))),
            ('/perception/objects','pp_msgs/msg/ObjectArray',
             ObjectArray(header=deepcopy(ego.header),tick=1,objects=[unknown,known]))]
        cdr=[(t,k,serialize_message(m),1_000_000_000) for t,k,m in messages]
        with patch('evaluate_final_carla_capture.source_files',return_value=[]),patch(
                'evaluate_final_carla_capture.records',return_value=iter(cdr)):
            rows,_,_,_=read_bag(Path('/not-opened'),ego_lateral_offset=.5)
        self.assertEqual(json.loads(rows[0]['object_track_ids']),[8])
        reference=json.loads(rows[0]['map_candidate_reference_json'])[0]
        self.assertEqual(reference['id'],999)
        self.assertEqual((reference['s_start'],reference['s_end'],reference['lateral_gap']),(22.,28.,1.5))
        self.assertEqual(rows[0]['map_reference_status'],'ACTUAL_DRIVING_LINE_MAP_REFERENCE')

    def test_real_cdr_missing_receipts_video_and_hash_guard(self):
        import rosbag2_py
        from rclpy.serialization import serialize_message
        from pp_msgs.msg import EgoState,SimEvent,TargetSpeed,SpeedRequest,RiskState,ZoneInfo,Occlusion,ControlCmd,SensorHealth,SensorStatus,DrivingMode
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import Image
        from std_msgs.msg import String
        from evaluate_final_carla_capture import evaluate
        import yaml
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);bag=root/'bag'
            writer=rosbag2_py.SequentialWriter()
            writer.open(rosbag2_py.StorageOptions(uri=str(bag),storage_id='sqlite3'),
                        rosbag2_py.ConverterOptions('',''))
            types={'/ego/state':'pp_msgs/msg/EgoState','/clock':'rosgraph_msgs/msg/Clock',
                   '/sim/events':'pp_msgs/msg/SimEvent','/control/target_speed':'pp_msgs/msg/TargetSpeed',
                   '/ego/camera/front/image_raw':'sensor_msgs/msg/Image',
                   '/system/supervisor_response_grace':'std_msgs/msg/String',
                   '/planning/speed_requests':'pp_msgs/msg/SpeedRequest',
                   '/planning/risk':'pp_msgs/msg/RiskState',
                   '/planning/zone_info':'pp_msgs/msg/ZoneInfo',
                   '/control/cmd':'pp_msgs/msg/ControlCmd','/system/health':'pp_msgs/msg/SensorHealth',
                   '/system/mode':'pp_msgs/msg/DrivingMode'}
            for topic,kind in types.items():
                writer.create_topic(rosbag2_py.TopicMetadata(name=topic,type=kind,serialization_format='cdr'))
            for i,row in enumerate(rows()):
                ego=EgoState(tick=row['tick'],speed=0.,route_s=row['route_s'])
                ego.header.frame_id='map';ego.pose.orientation.w=1.
                ego.header.stamp.sec,ego.header.stamp.nanosec=divmod(row['stamp_ns'],10**9)
                target=TargetSpeed(header=deepcopy(ego.header),tick=ego.tick,speed=0.,emergency=False,source='fixture')
                msgs=[('/ego/state',ego),('/clock',Clock(clock=deepcopy(ego.header.stamp))),
                      ('/control/target_speed',target),
                      ('/planning/risk',RiskState(header=deepcopy(ego.header),tick=ego.tick,
                          decision=RiskState.PEDESTRIAN_YIELD,critical_track_id=7)),
                      ('/planning/speed_requests',SpeedRequest(header=deepcopy(ego.header),
                          tick=ego.tick,speed=0.,emergency=(i==10),source='risk',
                          reason='STOPPING_ENVELOPE_EXCEEDED' if i==10 else 'OCCLUSION_CREEP_BOUND')),
                      ('/system/supervisor_response_grace',String(data=json.dumps(dict(
                          tick=ego.tick,stamp_ns=row['stamp_ns'],reason='RESPONSE_RECOVERED:fixture'))))]
                if i!=20:
                    commands=[('/control/cmd',ControlCmd(header=deepcopy(ego.header),tick=ego.tick,brake=.5)),
                              ('/system/health',SensorHealth(header=deepcopy(ego.header),tick=ego.tick,
                                  ego_state_ok=True,sensors=[SensorStatus(name='camera_front',ok=False,ticks_since_last=6)])),
                              ('/system/mode',DrivingMode(header=deepcopy(ego.header),tick=ego.tick,mode=DrivingMode.MRM))]
                    msgs.extend(commands)
                    if i==11:msgs.extend(commands)
                if i!=20:
                    zone_request=SpeedRequest(header=deepcopy(ego.header),tick=ego.tick,source='zone',
                        speed=0.,reason='LIDAR_CORRIDOR_BLOCKED')
                    zone_info=ZoneInfo(header=deepcopy(ego.header),tick=ego.tick,speed_limit=12.,
                        occlusions=[Occlusion(obstacle_id=9,s_start=20.,s_end=26.,lateral_gap=0.,cleared=False)])
                    msgs.extend([('/planning/speed_requests',zone_request),('/planning/zone_info',zone_info)])
                    if i==11:
                        msgs.extend([('/planning/speed_requests',zone_request),('/planning/zone_info',zone_info)])
                # Padded RGB rows test encoding and stride; these are synthetic frames.
                image=Image(header=deepcopy(ego.header),height=4,width=4,encoding='rgb8',
                            step=16,data=bytes([i,20,30]*4+[0,0,0,0])*4)
                if i!=10:
                    msgs.append(('/ego/camera/front/image_raw',image))
                for e in events(collision=True):
                    if e['tick']==ego.tick:
                        msgs.append(('/sim/events',SimEvent(header=deepcopy(ego.header),tick=ego.tick,
                            event=e['event'],actor_id=e.get('actor_id',0))))
                for topic,msg in msgs:
                    writer.write(topic,serialize_message(msg),row['stamp_ns']+10**12)
            del writer;gc.collect()
            (root/'scenario.yaml').write_text(yaml.safe_dump({'id':'synthetic_fixture','zones':[]}))
            manifest=dict(schema='troy.final.carla.v2',run_id='synthetic_fixture',case='custom',
                method='proposed',status='synthetic_fixture',head='fixture',parameters_verified=False,
                scenario_sha256=sha(root/'scenario.yaml'),
                bag_sha256={p.name:sha(p) for p in bag.glob('*.db3')},bridge_receipt_sha256=None)
            (root/'capture.json').write_text(json.dumps(manifest))
            report=evaluate(root,root/'evaluation',video=True)
            self.assertTrue(report['route_finished'])
            self.assertTrue(report['collision_observed'])
            self.assertIsNone(report['bridge_cycle_p95_ms'])
            self.assertIsNone(report['minimum_stop_front_clearance_m'])
            self.assertFalse(report['parameters_verified'])
            self.assertEqual(report['geometry_missing_ticks'],list(range(1,22)))
            self.assertEqual(report['target_missing_or_duplicate_ticks'],[])
            self.assertEqual(report['outputs_sha256']['ticks.csv'],sha(root/'evaluation/ticks.csv'))
            import csv
            with (root/'evaluation/ticks.csv').open() as stream: extracted=list(csv.DictReader(stream))
            self.assertEqual(extracted[10]['risk_decision'],'PEDESTRIAN_YIELD')
            self.assertEqual(extracted[10]['critical_track_id'],'7')
            self.assertEqual(extracted[10]['risk_request_count'],'1')
            self.assertEqual(extracted[10]['risk_emergency'],'True')
            self.assertEqual(extracted[10]['risk_reason'],'STOPPING_ENVELOPE_EXCEEDED')
            self.assertEqual(extracted[10]['zone_reason'],'LIDAR_CORRIDOR_BLOCKED')
            self.assertEqual(extracted[10]['zone_target_speed'],'0.0')
            self.assertEqual(json.loads(extracted[10]['zone_candidates_json'])[0]['id'],9)
            self.assertEqual(extracted[11]['zone_request_count'],'2')
            self.assertEqual(extracted[11]['zone_reason'],'')
            self.assertEqual(extracted[11]['zone_candidates_json'],'')
            self.assertEqual(extracted[20]['zone_request_count'],'0')
            self.assertEqual(extracted[20]['zone_reason'],'')
            self.assertEqual(extracted[10]['brake'],'0.5')
            self.assertEqual(extracted[10]['camera_ok'],'False')
            self.assertEqual(extracted[10]['camera_ticks_since_last'],'6')
            self.assertEqual(extracted[10]['mode'],'2')
            self.assertEqual(extracted[11]['mode_count'],'2')
            self.assertEqual(extracted[11]['brake'],'')
            self.assertEqual(extracted[20]['health_count'],'0')
            self.assertEqual(extracted[20]['camera_ok'],'')
            from final_scenario_review import review_capture
            reviewed=review_capture(root)
            self.assertFalse(reviewed['parameters_verified'])
            self.assertIsNone(reviewed['visible_pedestrian_detection']['metrics'])
            self.assertIsNone(reviewed['scenario_passed'])
            self.assertEqual(report['video']['frames'],21)
            self.assertEqual(report['video']['missing_camera_placeholders'],1)
            import cv2
            reader=cv2.VideoCapture(str(root/'evaluation/camera.mp4'))
            self.assertTrue(reader.isOpened())
            self.assertEqual(int(reader.get(cv2.CAP_PROP_FRAME_COUNT)),21)
            reader.release()
            manifest['bag_sha256']={'wrong.db3':'wrong'}
            (root/'capture.json').write_text(json.dumps(manifest))
            with self.assertRaisesRegex(ValueError,'BAG_HASH_MISMATCH'):
                evaluate(root,root/'invalid')



class BridgeReceiptTests(unittest.TestCase):
    def test_opt_in_disabled_creates_no_file(self):
        from pp_bridge.evaluation_capture import EvaluationCapture
        with patch.dict(os.environ,{},clear=True):
            self.assertIsNone(EvaluationCapture.from_environment())

    def test_actual_box_transforms_and_same_process_receipt(self):
        from types import SimpleNamespace as NS
        from pp_bridge.evaluation_capture import EvaluationCapture
        class V:
            def __init__(self,x=0.,y=0.,z=0.):
                self.x,self.y,self.z=x,y,z
        class Transform:
            def __init__(self,location=None,rotation=None):
                self.location=location or V();self.rotation=rotation or NS(yaw=0.)
            def transform(self,p):
                angle=math.radians(self.rotation.yaw)
                x,y=p.x,p.y
                p.x=self.location.x+x*math.cos(angle)-y*math.sin(angle)
                p.y=self.location.y+x*math.sin(angle)+y*math.cos(angle)
                p.z+=self.location.z
        class Box:
            extent=V(2.,1.,.5);location=V(.5,0.,0.);rotation=NS(yaw=0.)
            def get_world_vertices(self,transform):
                result=[]
                for x in (-1,1):
                    for y in (-1,1):
                        for z in (-1,1):
                            point=V(x*2.,y,z*.5)
                            Transform(self.location,self.rotation).transform(point)
                            transform.transform(point);result.append(point)
                return result
        actor=NS(id=7,type_id='vehicle.fixture',attributes={'role_name':'ego_vehicle'},
                 bounding_box=Box())
        wheel=NS(tire_friction=1.,radius=30.,damping_rate=0.,max_steer_angle=30.,
                 position=V(),max_brake_torque=1000.)
        pc=NS(mass=1000.,drag_coefficient=.3,center_of_mass=V(),max_rpm=5000.,moi=1.,
              damping_rate_full_throttle=.1,damping_rate_zero_throttle_clutch_engaged=2.,
              wheels=[wheel])
        actor.get_physics_control=lambda:pc
        transform=Transform(V(10.,20.),NS(yaw=90.))
        snapshot=NS(frame=42,timestamp=NS(elapsed_seconds=1.))
        snapshot.find=lambda identifier:NS(get_transform=lambda:transform)
        weather=NS(**{name:0. for name in ('cloudiness','precipitation',
            'precipitation_deposits','wind_intensity','sun_altitude_angle','fog_density','wetness')})
        world=NS(get_snapshot=lambda:snapshot,get_map=lambda:NS(name='fixture'),
                 get_weather=lambda:weather,
                 get_settings=lambda:NS(fixed_delta_seconds=.05,synchronous_mode=True))
        with tempfile.TemporaryDirectory() as directory:
            scenario=Path(directory)/'scenario.yaml';scenario.write_text('id: synthetic\n')
            bridge=NS(world=world,ego=actor,carla=NS(Location=V,Transform=Transform),
                      scn={'id':'synthetic'},p=lambda name:str(scenario),
                      client=NS(get_server_version=lambda:'synthetic'))
            receipt=EvaluationCapture(directory,'fixture')
            receipt.record(bridge,snapshot,NS(sec=1,nanosec=0),[],100,200,True)
            receipt.close()
            meta,frames=load_receipts(Path(directory)/'bridge_evaluation.jsonl',
                                     'fixture',sha(scenario))
            self.assertEqual(meta['ego_role'],'ego_vehicle')
            front=frames[42]['ego']['front_face']
            self.assertEqual({tuple(round(v,5) for v in p[:2]) for p in front},
                             {(9.,22.5),(11.,22.5)})
            values=frame_metrics(dict(tick=42,stamp_ns=10**9),frames[42])
            self.assertEqual(values['processing_ns'],100)
            self.assertIsNone(values['front_clearance_m'])
            self.assertTrue(values['geometry_covered'])


if __name__=='__main__':
    unittest.main(verbosity=2)
