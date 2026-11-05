"""Offline arithmetic on declared run records; no ROS, controller or dynamics."""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Sample:
    tick: int
    stamp_ns: int
    speed_mps: float
    accel_mps2: float
    front_clearance_m: float | None = None
    processing_ns: int | None = None


@dataclass(frozen=True)
class Collision:
    event_id: str
    stamp_ns: int


@dataclass(frozen=True)
class Run:
    run_id: str
    method: str
    scenario_id: str
    condition_id: str
    seed: int
    origin: str
    start_gate: str
    finish_gate: str
    samples: tuple
    completed: bool = False
    collisions: tuple | None = None
    collision_log_complete: bool = False


@dataclass(frozen=True)
class Policy:
    v_stop_mps: float = 0.1
    stop_hold_s: float = 0.5
    max_sample_gap_s: float = 0.25


def finite(value):
    try:
        return type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        return False


def text(value):
    return isinstance(value, str) and bool(value.strip())


def seconds(nanoseconds):
    try:
        value = nanoseconds/1_000_000_000
    except OverflowError:
        raise ValueError('METRIC_NUMERIC_RANGE') from None
    if not finite(value):
        raise ValueError('METRIC_NUMERIC_RANGE')
    return value


def evaluate(run, policy=Policy()):
    if (not all(finite(v) and v >= 0 for v in vars(policy).values())
            or policy.stop_hold_s <= 0 or policy.max_sample_gap_s <= 0
            or not finite(policy.max_sample_gap_s*1e9)):
        raise ValueError('INVALID_METRIC_POLICY')
    if (not isinstance(run, Run) or not all(text(v) for v in
            (run.run_id, run.scenario_id, run.condition_id, run.start_gate, run.finish_gate))
            or run.start_gate == run.finish_gate
            or run.method not in ('proposed', 'aeb', 'fixed_slow')
            or run.origin not in ('synthetic', 'carla', 'physical')
            or type(run.seed) is not int or run.seed < 0
            or type(run.completed) is not bool or type(run.collision_log_complete) is not bool
            or not isinstance(run.samples, (tuple, list)) or len(run.samples) < 2):
        raise ValueError('INVALID_RUN_METADATA_OR_SAMPLES')
    samples = run.samples
    previous, jerks = None, []
    for sample in samples:
        if (not isinstance(sample, Sample) or type(sample.tick) is not int or sample.tick < 0
                or type(sample.stamp_ns) is not int or sample.stamp_ns <= 0
                or not finite(sample.speed_mps) or sample.speed_mps < 0
                or not finite(sample.accel_mps2)
                or (sample.front_clearance_m is not None and not finite(sample.front_clearance_m))
                or (sample.processing_ns is not None and
                    (type(sample.processing_ns) is not int or sample.processing_ns < 0
                     or not finite(sample.processing_ns)))):
            raise ValueError('INVALID_SAMPLE')
        if previous:
            delta_ns = sample.stamp_ns-previous.stamp_ns
            if sample.tick != previous.tick+1 or delta_ns <= 0:
                raise ValueError('NONCONTIGUOUS_TICK_OR_NONMONOTONIC_TIME')
            if delta_ns > policy.max_sample_gap_s*1e9+1e-6:
                raise ValueError('SAMPLE_GAP_EXCEEDS_POLICY')
            jerks.append(abs((float(sample.accel_mps2)-float(previous.accel_mps2))/seconds(delta_ns)))
        previous = sample
    first, last = samples[0].stamp_ns, samples[-1].stamp_ns
    duration = seconds(last-first)
    if run.collisions is None:
        if run.collision_log_complete:
            raise ValueError('COMPLETE_COLLISION_LOG_WITHOUT_EVENT_LIST')
        events = ()
    elif isinstance(run.collisions, (tuple, list)):
        events = run.collisions
    else:
        raise ValueError('INVALID_COLLISION_COLLECTION')
    identifiers = set()
    for event in events:
        if (not isinstance(event, Collision) or not text(event.event_id)
                or event.event_id in identifiers or type(event.stamp_ns) is not int
                or not first <= event.stamp_ns <= last):
            raise ValueError('INVALID_DUPLICATE_OR_OUTSIDE_COLLISION')
        identifiers.add(event.event_id)

    # Qualify whole contiguous stopped episodes only after the hold duration.
    stopped, episode = [], []
    for sample in list(samples)+[None]:
        if sample is not None and sample.speed_mps <= policy.v_stop_mps:
            episode.append(sample)
            continue
        if len(episode) >= 2 and seconds(episode[-1].stamp_ns-episode[0].stamp_ns) >= policy.stop_hold_s-1e-12:
            stopped.extend(episode)
        episode = []
    clearance = (min(s.front_clearance_m for s in stopped)
                 if stopped and all(s.front_clearance_m is not None for s in stopped) else None)
    processing = [s.processing_ns/1e6 for s in samples if s.processing_ns is not None]
    complete_processing = len(processing) == len(samples)
    metrics = dict(
        recorded_duration_s=duration,
        traversal_time_s=duration if run.completed else None,
        collision_event_count=len(events) if run.collision_log_complete else None,
        collision_observed=True if events else False if run.collision_log_complete else None,
        sampled_stop_clearance_m=clearance,
        sampled_max_decel_mps2=max(0.0, max(-s.accel_mps2 for s in samples)),
        sampled_max_abs_jerk_mps3=max(jerks),
        processing_mean_ms=math.fsum(v/len(processing) for v in processing) if complete_processing else None,
        processing_p95_ms=sorted(processing)[math.ceil(.95*len(processing))-1] if complete_processing else None)
    if any(v is not None and not finite(v) for v in metrics.values() if type(v) is not bool):
        raise ValueError('METRIC_NUMERIC_RANGE')
    return dict(run_id=run.run_id, method=run.method, origin=run.origin,
                completed=run.completed, metrics=metrics,
                coverage=dict(samples=len(samples), observed_collision_records=len(events),
                              collision_log_complete=run.collision_log_complete,
                              qualified_stop_samples=len(stopped),
                              missing_stop_clearance_samples=sum(s.front_clearance_m is None for s in stopped),
                              processing_samples=len(processing),
                              missing_processing_samples=len(samples)-len(processing)),
                policy=dict(vars(policy)))


def compare(runs, policy=Policy()):
    if not isinstance(runs, (tuple, list)) or len(runs) != 3:
        raise ValueError('THREE_METHOD_RUNS_REQUIRED')
    rows = [evaluate(run, policy) for run in runs]
    if ({r.method for r in runs} != {'proposed', 'aeb', 'fixed_slow'}
            or len({r.run_id for r in runs}) != 3):
        raise ValueError('DUPLICATE_METHOD_OR_RUN_ID')
    conditions = {(r.scenario_id, r.condition_id, r.seed, r.origin, r.start_gate, r.finish_gate)
                  for r in runs}
    if len(conditions) != 1:
        raise ValueError('COMPARISON_CONDITIONS_DIFFER')
    baseline = next(row['metrics']['traversal_time_s'] for row in rows if row['method'] == 'aeb')
    for row in rows:
        duration = row['metrics']['traversal_time_s']
        delta = (duration/baseline-1)*100 if duration is not None and baseline is not None and baseline > 0 else None
        if delta is not None and not finite(delta):
            raise ValueError('COMPARISON_NUMERIC_RANGE')
        row['traversal_increase_vs_aeb_pct'] = delta
    return dict(scope='synthetic_arithmetic_only' if runs[0].origin == 'synthetic' else 'declared_run_metrics_only',
                closed_loop_provenance_verified=False,
                scenario_id=runs[0].scenario_id, condition_id=runs[0].condition_id,
                seed=runs[0].seed, origin=runs[0].origin, rows=rows)
