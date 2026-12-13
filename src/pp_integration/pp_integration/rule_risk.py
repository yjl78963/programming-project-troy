"""Risk evaluator + traffic-rule stops (scenarios 5 and 6, Kim Jaewon 12/14).

Runs the same risk class the presentation launch would run and lowers its speed request with
rule_stop_core.RuleStopCore. Nothing in the risk class is changed: only the outgoing
SpeedRequest is capped, so the rule can make the car slower, never faster.

    python3 -m pp_integration.rule_risk --base pp_planning.presentation_creep_risk --ros-args ...

Started by pp_bringup/launch/demo.launch.py (wraps presentation_trial.launch.py, so the
hash-pinned integ.launch.py / risk_ctx.py are not touched).

Static stops come from the scenario file (rule_stops: list of {kind, s, dwell[, pass_speed,
pass_until]}; scripts/find_crosswalks.py fills it from the CARLA map). School-bus stops are
added at run time from the LiDAR stationary candidates in /planning/zone_info.
Status (one JSON per tick with a cap or a transition): /planning/rule_status.
"""
import importlib
import json
import os
import sys

import rclpy
import yaml
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.qos import QoSProfile, ReliabilityPolicy

from .rule_stop_core import RuleStopCore

BASES = {
    'pp_planning.presentation_creep_risk': 'PresentationCreepRisk',
    'pp_planning.presentation_risk': 'PresentationRisk',
    'pp_integration.risk_ctx': 'RiskEvaluatorCtx',
    'pp_integration.risk_ctx_p0': 'RiskEvaluatorCtxP0',
}
PARAMS = dict(rule_scenario='', rule_decel=1.5, rule_stop_margin=0.5, rule_v_stop=0.1,
              rule_front=2.4, rule_rear=2.4, crosswalk_dwell=2.0, school_bus=True,
              bus_min_length=8.0, bus_max_gap=3.5, bus_dwell=3.0, bus_pass_speed=2.78)


def make_class(base):
    class RuleRisk(base):
        def __init__(self, **kwargs):
            super().__init__(**kwargs)
            for name, value in PARAMS.items():
                self.declare_parameter(name, value)
            p = lambda n: self.get_parameter(n).value
            self.rule = RuleStopCore(decel=float(p('rule_decel')), stop_margin=float(p('rule_stop_margin')),
                                     v_stop=float(p('rule_v_stop')), front=float(p('rule_front')),
                                     rear=float(p('rule_rear')), bus_min_length=float(p('bus_min_length')),
                                     bus_max_gap=float(p('bus_max_gap')), bus_dwell=float(p('bus_dwell')),
                                     bus_pass_speed=float(p('bus_pass_speed')))
            self.school_bus = bool(p('school_bus'))
            path = os.path.expanduser(str(p('rule_scenario')))
            stops = []
            if path:
                stops = (yaml.safe_load(open(path)) or {}).get('rule_stops') or []
            for item in stops:
                self.rule.add_static(str(item['kind']), float(item['s']),
                                     float(item.get('dwell', p('crosswalk_dwell'))),
                                     item.get('pass_speed'), item.get('pass_until'))
            self.rule_pub = self.create_publisher(
                DiagnosticArray, '/planning/rule_status',
                QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
            self._rule_ego = {}
            publish = self.request_pub.publish

            def ruled(msg):
                ego = self._rule_ego.pop(msg.tick, None)
                if ego is not None:
                    self._apply_rule(msg, ego)
                publish(msg)
            self.request_pub.publish = ruled
            self.get_logger().info(f'rule stops: {len(stops)} static from {path or "-"}, '
                                   f'school_bus={self.school_bus}, decel={self.rule.decel}')

        def on_ego(self, msg):
            self._rule_ego[msg.tick] = msg
            if len(self._rule_ego) > 50:
                for tick in sorted(self._rule_ego)[:-50]:
                    del self._rule_ego[tick]
            return super().on_ego(msg)

        def _apply_rule(self, msg, ego):
            t = ego.header.stamp.sec+ego.header.stamp.nanosec*1e-9
            added = []
            if self.school_bus:
                zone = self.message('zone', ego.tick)
                if zone is not None:
                    added = self.rule.observe_occlusions(ego.route_s, (
                        (o.obstacle_id, o.s_start, o.s_end, o.lateral_gap) for o in zone.occlusions))
            cap, reason, events = self.rule.update(t, ego.route_s, ego.speed)
            applied = cap is not None and cap < msg.speed
            if applied:
                msg.speed, msg.reason = float(cap), f'{reason}; {msg.reason}'
            for stop in added:
                self.get_logger().info(f'school bus stop added: stop_s={stop.stop_s:.1f} '
                                       f'pass_until={stop.pass_until_s:.1f} key={stop.key}')
            for event in events:
                self.get_logger().info(f'rule {event[0]} {event[1]}: {event[2]} -> {event[3]} '
                                       f'd={event[4]} t={event[5]}')
            if cap is not None or events or added:
                st = DiagnosticStatus(name='rule_stop', message=reason or '', values=[
                    KeyValue(key='tick', value=str(ego.tick)),
                    KeyValue(key='json', value=json.dumps(dict(
                        tick=ego.tick, route_s=round(ego.route_s, 2), speed=round(ego.speed, 3),
                        cap=None if cap is None else round(cap, 3), applied=applied,
                        events=[list(map(str, e)) for e in events],
                        stops=[(s.kind, round(s.stop_s, 1), s.state) for s in self.rule.stops])))])
                out = DiagnosticArray(status=[st])
                out.header = ego.header
                self.rule_pub.publish(out)
    return RuleRisk


def main():
    args = list(sys.argv[1:])
    base_module = 'pp_planning.presentation_creep_risk'
    if '--base' in args:
        i = args.index('--base')
        base_module = args[i+1]
        del args[i:i+2]
    if base_module not in BASES:
        raise SystemExit(f'unknown --base {base_module}')
    base = getattr(importlib.import_module(base_module), BASES[base_module])
    rclpy.init(args=[sys.argv[0], *args])
    node = None
    try:
        node = make_class(base)()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
