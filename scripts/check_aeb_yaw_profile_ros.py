#!/usr/bin/env python3
"""Reproduce the reported startup rejection and check the straight-road profile."""
import argparse
import hashlib
from html import escape
import json
import math
from pathlib import Path
import tempfile
import traceback

import rclpy
from rclpy.parameter import Parameter
import yaml

from check_p0_aeb_ros import Harness

ROOT = Path(__file__).resolve().parents[1]
PROFILE = ROOT/'src/pp_bringup/config/aeb_straight_trial.yaml'
BASE = ROOT/'src/pp_bringup/config/aeb_baseline.yaml'


def yaw(value, pitch=0.):
    def mutate(ego):
        ego.yaw_rate = value
        ego.pose.orientation.y = math.sin(pitch/2)
        ego.pose.orientation.w = math.cos(pitch/2)
    return mutate


def run():
    base = yaml.safe_load(BASE.read_text())['aeb_baseline']['ros__parameters']
    assert base['max_yaw_rate'] == .01 and base['max_tilt'] == .02
    assert yaml.safe_load(PROFILE.read_text()) == {'aeb_baseline': {'ros__parameters': {'max_yaw_rate': .05}}}
    watched = {name: hashlib.sha256((ROOT/name).read_bytes()).hexdigest() for name in (
        'src/pp_bringup/config/aeb_straight_trial.yaml', 'src/pp_bringup/config/aeb_baseline.yaml',
        'src/pp_bringup/launch/presentation_trial.launch.py', 'src/pp_bringup/launch/p0_aeb_trial.launch.py',
        'src/pp_safety/pp_safety/aeb_node.py', 'src/pp_safety/pp_safety/aeb_speed_trial.py',
        'scripts/check_p0_aeb_ros.py', 'scripts/check_aeb_yaw_profile_ros.py')}
    cases = []

    def exercise(name, function, legacy=False):
        h = None
        try:
            h = Harness(aeb_profile=None if legacy else PROFILE)
            function(h)
            cases.append(dict(name=name, status='passed', effective_max_yaw_rate=h.aeb.p['max_yaw_rate'],
                              effective_max_tilt=h.aeb.p['max_tilt'], observations=h.result()))
            print('AEB_YAW_CASE=' + name + ':passed', flush=True)
        finally:
            if h is not None:
                h.close()
            elif rclpy.ok():
                rclpy.shutdown()

    def denied(h, value, pitch=0., reason='PLANAR_CONSTANT_HEADING_MODEL_EXCEEDED'):
        h.ready()
        h.step(5, speed=.54, mutate_ego=yaw(value, pitch))
        h.denied(5, reason)
        assert any('INPUT_MISSING:aeb_baseline' in m.reason for m in h.modes)

    exercise('legacy_0_01_reproduces_reported_request_loss_and_latch',
             lambda h: denied(h, -.014, -.0017), legacy=True)

    def reported(h):
        h.ready()
        target, ego = h.step(5, speed=.54, mutate_ego=yaw(-.014, -.0017))
        request = [m for m in h.requests if m.tick == 5][-1]
        assert request.header == ego.header and request.speed == target.speed == 8.
        assert not request.emergency and not target.emergency and not h.supervisor.state.latched
        assert ego.yaw_rate == -.014 and ego.pose.orientation.y == math.sin(-.0017/2)
        target, _ = h.step(6, speed=.54)
        assert target.speed == 8. and not h.supervisor.state.latched
    exercise('reported_negative_spike_keeps_request_and_next_tick_running', reported)

    def boundary(h):
        h.ready()
        for tick, value in ((5, .014), (6, .05), (7, -.05)):
            target, ego = h.step(tick, speed=.54, mutate_ego=yaw(value))
            request = [m for m in h.requests if m.tick == tick][-1]
            assert request.header == ego.header and target.speed == request.speed == 8.
            assert not target.emergency and not h.supervisor.state.latched
    exercise('positive_spike_and_both_inclusive_0_05_boundaries_respond', boundary)

    def ttc(h):
        h.ready()
        target, ego = h.step(5, speed=5., people=[(7.3, 0., 0., 0., 2)], mutate_ego=yaw(-.014))
        request = [m for m in h.requests if m.tick == 5][-1]
        assert request.reason == 'AEB_TTC' and request.header == ego.header
        assert target.speed == request.speed == 0. and target.emergency and request.emergency
        assert not h.supervisor.state.latched
    exercise('reported_yaw_still_delivers_confirmed_TTC_braking', ttc)
    exercise('just_above_positive_limit_still_rejected', lambda h: denied(h, math.nextafter(.05, math.inf)))
    exercise('just_below_negative_limit_still_rejected', lambda h: denied(h, math.nextafter(-.05, -math.inf)))
    exercise('tilt_limit_0_02_is_unchanged', lambda h: denied(h, -.014, .021))
    exercise('nonfinite_yaw_still_rejected',
             lambda h: denied(h, float('nan'), reason='INVALID_EGO_POSE_OR_SPEED'))

    def policy(h):
        assert h.aeb.p['max_yaw_rate'] == .05
        for name, value in base.items():
            if name not in ('use_sim_time', 'max_yaw_rate'):
                assert h.aeb.p[name] == value, name
        assert not h.aeb.set_parameters([Parameter('max_yaw_rate', value=.1)])[0].successful
        assert h.aeb.p['max_yaw_rate'] == h.aeb.get_parameter('max_yaw_rate').value == .05
    exercise('only_yaw_limit_overridden_and_runtime_policy_frozen', policy)
    assert all(hashlib.sha256((ROOT/name).read_bytes()).hexdigest() == value for name, value in watched.items())
    return dict(status='passed', case_count=len(cases), cases=cases, source_sha256=watched,
                synthetic_inputs=True, CARLA_started=False, actual_report_csv_received=False,
                straight_road_profile_only=True, source_unchanged=True,
                source_comment='https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6737166395')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-root', type=Path, default=Path.home()/'pp_notes/aeb_yaw')
    args = parser.parse_args()
    args.output_root = args.output_root.expanduser()
    args.output_root.mkdir(parents=True, exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix='aeb_yaw_', dir=args.output_root))
    try:
        result = run()
        code = 0
    except Exception as error:
        result = dict(status='error', error=str(error), traceback=traceback.format_exc())
        code = 1
    (out/'summary.json').write_text(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False) + '\n')
    text = {k: result[k] for k in ('status', 'case_count', 'straight_road_profile_only')} if code == 0 else result
    page = '<meta charset="utf-8"><h1>AEB 직선 평가 yaw 설정 회귀</h1><p>합성 ROS 입력으로 보고된 출발 거부와 새 설정을 대조합니다. 실제 CARLA 재시험은 별도입니다.</p><pre>'
    (out/'index.html').write_text(page + escape(json.dumps(text, ensure_ascii=False, indent=2)) + '</pre>')
    print('REPORT_HTML=' + str(out/'index.html') + '\nRESULT_DIR=' + str(out) + '\n' +
          ('AEB_YAW_PROFILE_CHECK_PASS' if code == 0 else 'AEB_YAW_PROFILE_CHECK_FAIL'), flush=True)
    return code


if __name__ == '__main__':
    raise SystemExit(main())
