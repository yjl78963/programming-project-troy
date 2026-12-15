"""Opt-in evaluation receipts. No captured GT is supplied to planning nodes."""
import hashlib
import json
import os
from pathlib import Path
import time

SPAN = 'after_world_tick_before_sensor_wait_to_after_control_apply'


def xyz(v):
    return [float(v.x), float(v.y), float(v.z)]


def actor_box(actor, snapshot, carla, front=False):
    state = snapshot.find(actor.id)
    if state is None:
        raise RuntimeError('EVALUATION_ACTOR_NOT_IN_SNAPSHOT')
    transform, box = state.get_transform(), actor.bounding_box
    result = dict(actor_id=actor.id, type_id=actor.type_id,
                  role=actor.attributes.get('role_name'),
                  corners=[xyz(v) for v in box.get_world_vertices(transform)])
    if front:
        local = carla.Transform(box.location, box.rotation)
        points = []
        for y, z in ((-1, -1), (-1, 1), (1, 1), (1, -1)):
            point = carla.Location(x=box.extent.x, y=y*box.extent.y, z=z*box.extent.z)
            local.transform(point)
            transform.transform(point)
            points.append(xyz(point))
        result['front_face'] = points
    return result


class EvaluationCapture:
    def __init__(self, directory, run_id):
        self.directory = Path(directory)
        self.run_id = run_id
        self.stream = (self.directory/'bridge_evaluation.jsonl').open('x')
        self.count = 0
        self.pid = os.getpid()

    @classmethod
    def from_environment(cls):
        directory = os.environ.get('TROY_EVALUATION_CAPTURE_DIR')
        if not directory:
            return None
        run_id = os.environ.get('TROY_EVALUATION_RUN_ID')
        if not run_id:
            raise RuntimeError('EVALUATION_RUN_ID_MISSING')
        return cls(directory, run_id)

    def write(self, value):
        self.stream.write(json.dumps(dict(run_id=self.run_id, **value),
                                     allow_nan=False, separators=(',', ':'))+'\n')
        self.stream.flush()

    def record(self, bridge, snapshot, stamp, actors, start_ns, end_ns, command_ok, visibility_available=False,decision_start_ns=None,decision_end_ns=None,perception_inputs_current=None,stage_times=None):
        if snapshot.frame != bridge.world.get_snapshot().frame:
            raise RuntimeError('EVALUATION_WORLD_ADVANCED')
        if not self.count:
            pc = bridge.ego.get_physics_control()
            settings = bridge.world.get_settings()
            weather = bridge.world.get_weather()
            scenario_bytes = Path(os.path.expanduser(bridge.p('scenario_file'))).read_bytes()
            self.write(dict(kind='metadata', schema='troy.bridge.evaluation.v1',
                pid=self.pid, clock='time.monotonic_ns', span=SPAN,
                coordinates='CARLA world x,y,z meters; planar distances use world XY',
                ego_role=bridge.ego.attributes.get('role_name'), ego_id=bridge.ego.id,
                ego_type_id=bridge.ego.type_id,
                scenario_sha256=hashlib.sha256(scenario_bytes).hexdigest(),
                scenario=bridge.scn, map=bridge.world.get_map().name,
                server_version=bridge.client.get_server_version(),
                fixed_delta_seconds=settings.fixed_delta_seconds,
                synchronous_mode=settings.synchronous_mode,
                physics=dict(mass=pc.mass, drag_coefficient=pc.drag_coefficient,
                    center_of_mass=xyz(pc.center_of_mass), max_rpm=pc.max_rpm, moi=pc.moi,
                    damping_rate_full_throttle=pc.damping_rate_full_throttle,
                    damping_rate_zero_throttle_clutch_engaged=pc.damping_rate_zero_throttle_clutch_engaged,
                    wheels=[dict(tire_friction=w.tire_friction, radius=w.radius,
                        damping_rate=w.damping_rate, max_steer_angle=w.max_steer_angle,
                        position=xyz(w.position), max_brake_torque=w.max_brake_torque) for w in pc.wheels]),
                weather={k:float(getattr(weather,k)) for k in (
                    'cloudiness','precipitation','precipitation_deposits','wind_intensity',
                    'sun_altitude_angle','fog_density','wetness')},
                source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()))
        self.write(dict(kind='frame', tick=int(snapshot.frame),
            stamp_ns=stamp.sec*10**9+stamp.nanosec,
            snapshot_ns=round(snapshot.timestamp.elapsed_seconds*10**9),
            start_ns=start_ns, end_ns=end_ns, pid=self.pid, span=SPAN,
            command_received=command_ok,gt_visibility_frame_available=bool(visibility_available),
            perception_judgment_start_ns=decision_start_ns,perception_judgment_end_ns=decision_end_ns,
            perception_inputs_current=perception_inputs_current,stage_times=stage_times,
            ego=actor_box(bridge.ego, snapshot, bridge.carla, front=True),
            pedestrians=[actor_box(a, snapshot, bridge.carla) for a, kind in actors if kind=='walker']))
        self.count += 1

    def close(self):
        if not self.stream.closed:
            self.write(dict(kind='closed', frames=self.count))
            self.stream.close()
