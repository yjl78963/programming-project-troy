#!/usr/bin/env python3
"""Profile active Fusion callbacks during original sensor replay; no pipeline claim."""
import argparse
from collections import Counter
from contextlib import ExitStack, contextmanager
import csv
from functools import wraps
import hashlib
import json
import math
from pathlib import Path
from types import SimpleNamespace
import sys
import time
from unittest.mock import patch


STAGES = ('drain', 'decode', 'core_update_inclusive',
          'projection_support_inclusive', 'finish_publish_inclusive')
TIME_FIELDS = {'processing_ms', 'publish_latency_ms', 'response_wait_ms'}


def statistics(values):
    values = sorted(values)
    if not values:
        return dict(samples=0, mean_ms=None, p95_ms=None, maximum_ms=None,
                    over_50ms=0)
    return dict(samples=len(values), mean_ms=sum(values)/len(values)/1e6,
                p95_ms=values[math.ceil(.95*len(values))-1]/1e6,
                maximum_ms=values[-1]/1e6,
                over_50ms=sum(v > 50_000_000 for v in values))


class Recorder:
    """Single executor thread; accumulate every active callback, including retries."""
    def __init__(self, wall=time.perf_counter_ns, cpu=time.thread_time_ns):
        self.wall, self.cpu = wall, cpu
        self.active_key = None
        self.frames = {}

    def frame(self):
        if self.active_key is None:
            return None
        session, tick, stamp = self.active_key
        return self.frames.setdefault(self.active_key, dict(
            session=session, tick=tick, stamp_ns=stamp, completed=False, stages={}))

    def call(self, stage, function, *args, **kwargs):
        frame = self.frame()
        if frame is None:
            return function(*args, **kwargs)
        wall, cpu = self.wall(), self.cpu()
        try:
            return function(*args, **kwargs)
        finally:
            elapsed_wall, elapsed_cpu = self.wall()-wall, self.cpu()-cpu
            value = frame['stages'].setdefault(stage, dict(calls=0, wall_ns=0, thread_cpu_ns=0))
            value['calls'] += 1
            value['wall_ns'] += elapsed_wall
            value['thread_cpu_ns'] += elapsed_cpu


def compare_csv(actual_path, baseline_path):
    def read(path):
        with path.open(newline='') as stream:
            reader = csv.DictReader(stream)
            fields = reader.fieldnames
            rows = list(reader)
        identities = [(r['tick'], r['stamp_ns']) for r in rows]
        if len(set(identities)) != len(identities):
            raise ValueError('DUPLICATE_CSV_TICK_STAMP')
        return fields, rows
    fields, actual = read(actual_path)
    expected_fields, expected = read(baseline_path)
    if fields != expected_fields:
        raise ValueError('BASELINE_CSV_SCHEMA_MISMATCH')
    failures = []
    if [(r['tick'], r['stamp_ns']) for r in actual] != [(r['tick'], r['stamp_ns']) for r in expected]:
        raise ValueError('BASELINE_CSV_FRAME_COVERAGE_MISMATCH')
    checked = [f for f in fields if f not in TIME_FIELDS]
    for row, old in zip(actual, expected):
        changes = {f: dict(baseline=old[f], profiled=row[f]) for f in checked if row[f] != old[f]}
        if changes:
            failures.append(dict(tick=int(row['tick']), changes=changes))
    return dict(equal=not failures, frames=len(actual), compared_fields=checked,
                excluded_time_fields=sorted(TIME_FIELDS), differing_frames=len(failures),
                failures=failures,
                scope='Replay CSV fields; not complete ROS CDR byte equivalence')


def check_source_changes(baseline, current, allowed=()):
    if set(baseline) != set(current):
        raise ValueError('BASELINE_DECISION_FILE_SET_MISMATCH')
    changes = {name: dict(baseline=baseline[name], profiled=current[name])
               for name in baseline if baseline[name] != current[name]}
    if set(allowed) != set(changes):
        raise ValueError('BASELINE_DECISION_SOURCE_MISMATCH:declare exact changed files')
    return changes


@contextmanager
def profile_scope(recorder):
    from pp_tracking import fusion_node, fusion_tracking_core
    from pp_tracking.partial_fusion import PartialObservationFusion
    from pp_tracking.partial_position_core import PartialPositionFusion
    original_drain = fusion_node.FusionTracker.drain

    @wraps(original_drain)
    def drain(node):
        if node.pending is None or node.done == node.last_key:
            return original_drain(node)
        key = (node.session, *node.last_key)
        previous = recorder.active_key
        recorder.active_key = key
        frame = recorder.frame()
        cloud = node.caches['points'].get(key[2])
        detections = node.caches['detections'].get(key[1])
        frame.update(cloud_points=(cloud[0].width*cloud[0].height if cloud else None),
                     detections=(len(detections[0].detections) if detections else None))
        try:
            return recorder.call('drain', original_drain, node)
        finally:
            frame['completed'] = node.done == node.last_key
            recorder.active_key = previous

    def wrapped(function, stage):
        @wraps(function)
        def measured(*args, **kwargs):
            return recorder.call(stage, function, *args, **kwargs)
        return measured

    with ExitStack() as stack:
        for owner, name, stage in (
                (fusion_node, 'xyz_points', 'decode'),
                (PartialPositionFusion, 'update', 'core_update_inclusive'),
                (fusion_tracking_core, 'fuse', 'projection_support_inclusive'),
                (PartialObservationFusion, 'finish', 'finish_publish_inclusive')):
            stack.enter_context(patch.object(owner, name, wrapped(getattr(owner, name), stage)))
        stack.enter_context(patch.object(fusion_node.FusionTracker, 'drain', drain))
        yield


def summarize_frames(frames):
    def group(selected):
        return {stage: {clock: statistics([
                    row['stages'].get(stage, {}).get(clock, 0) for row in selected])
                       for clock in ('wall_ns', 'thread_cpu_ns')}
                for stage in STAGES}
    return dict(all=group(frames),
                empty_detections=group([f for f in frames if f.get('detections') == 0]),
                with_detections=group([f for f in frames if (f.get('detections') or 0) > 0]))


def execute(bag, baseline, out, allowed_source_changes=()):
    import replay_full_sensor_bag as replay
    from replay_recorded_recovery import digest
    old = json.loads((baseline/'summary.json').read_text())
    if old.get('status') != 'passed':
        raise ValueError('PASSED_BASELINE_REQUIRED')
    expected = replay.decision_hashes(True)
    source_changes = check_source_changes(old['decision_source_sha256'], expected,
                                          allowed_source_changes)
    recorder = Recorder()
    args = SimpleNamespace(bag=bag, mode='aeb', working_tree=True,
                           through_tick=None, keep_index=False,
                           zone_deadline=False, stopped_hold_audit=True)
    with profile_scope(recorder):
        result = replay.run(args, out)
    (out/'summary.json').write_text(json.dumps(result, ensure_ascii=False, indent=2)+'\n')
    comparison = compare_csv(out/'ticks.csv', baseline/'ticks.csv')
    frames = list(recorder.frames.values())
    with (out/'ticks.csv').open(newline='') as stream:
        rows = list(csv.DictReader(stream))
    covered = {(f['tick'], f['stamp_ns']) for f in frames}
    required = {(int(r['tick']), int(r['stamp_ns'])) for r in rows}
    hashes_equal = sorted(old['source_files_sha256'].values()) == sorted(result['source_files_sha256'].values())
    checks = dict(declared_source_changes_only=True,
                  replay_passed=result['status'] == 'passed',
                  original_bag_matches_baseline=hashes_equal,
                  every_frame_profiled=covered == required and len(frames) == len(rows),
                  every_frame_completed=all(f['completed'] for f in frames),
                  CSV_semantics_match_unprofiled_baseline=comparison['equal'])
    report = dict(status='passed' if all(checks.values()) else 'failed', checks=checks,
        command=sys.argv, baseline_directory=str(baseline), bag=str(bag),
        source_HEAD=result['decision_parent_commit'], frames=len(frames),
        decision_source_comparison=dict(identical=not source_changes, changes=source_changes),
        metrics=summarize_frames(frames), measurements=frames,
        fusion_status_counts=dict(Counter(r['fusion_status'] for r in rows)),
        cloud_points=dict(minimum=min(f['cloud_points'] for f in frames),
                          maximum=max(f['cloud_points'] for f in frames)),
        semantic_comparison=comparison,
        clocks=dict(wall='perf_counter_ns', CPU='thread_time_ns'),
        aggregation='Per frame sum of every active drain call, including retry calls. Absent stages are zero. p95 uses nearest rank.',
        nested_stages='drain includes decode/core/finish; core includes projection. Do not add nested times.',
        scope='Instrumented active Fusion callback execution only. Excludes source reading, DDS/input waits between callbacks, detection, Risk, AEB, control and CARLA.',
        overhead='Clock reads and wrappers perturb execution and can affect unchanged deadlines. CSV output changes fail the comparison.',
        whole_pipeline_20hz_validated=False, closed_loop_validated=False,
        source_files_sha256=result['source_files_sha256'],
        tool_sha256={str(p.relative_to(replay.ROOT)):digest(p) for p in (
            Path(__file__).resolve(), replay.ROOT/'scripts/replay_full_sensor_bag.py',
            replay.ROOT/'scripts/replay_recorded_recovery.py')})
    (out/'profile.json').write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n')
    print('RECORDED_FUSION_PROFILE', report['status'], len(frames),
          report['metrics']['all']['drain']['wall_ns'], flush=True)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bag', type=Path, required=True)
    parser.add_argument('--baseline', type=Path, required=True)
    parser.add_argument('--output-root', type=Path, required=True)
    parser.add_argument('--allow-source-change', action='append', default=[], metavar='REPO_PATH',
                        help='Declare each changed decision file; default requires identical sources')
    args = parser.parse_args()
    bag, baseline, out = (p.expanduser().resolve() for p in (args.bag, args.baseline, args.output_root))
    source_parent = bag if bag.is_dir() else bag.parent
    if out.is_relative_to(source_parent) or out.is_relative_to(baseline) or baseline.is_relative_to(out):
        parser.error('output-root must be separate from input bag and baseline')
    out.mkdir(parents=True, exist_ok=False)
    try:
        report = execute(bag, baseline, out, args.allow_source_change)
    except Exception as error:
        report = dict(status='inconclusive', error=type(error).__name__+':'+str(error))
        (out/'profile.json').write_text(json.dumps(report, indent=2)+'\n')
        print('RECORDED_FUSION_PROFILE inconclusive', report['error'], flush=True)
    return 0 if report['status'] == 'passed' else 1 if report['status'] == 'failed' else 2


if __name__ == '__main__':
    raise SystemExit(main())
