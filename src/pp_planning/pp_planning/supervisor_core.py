"""Stateless per-tick decisions from the 2026-11-04 agreement.

This is not a ROS node. MRM/MRC latching, reset, and stop detection belong
to the next state-machine step. Time/configuration values are caller inputs.
"""

from dataclasses import dataclass
import math
from typing import Mapping, Optional


@dataclass(frozen=True)
class Request:
    tick: int
    speed: float
    emergency: bool = False


@dataclass(frozen=True)
class Health:
    tick: int
    sensor_fault: bool = False
    ego_ok: bool = True
    complete: bool = True


@dataclass(frozen=True)
class Decision:
    speed: float
    emergency: bool
    source: str
    kind: str
    reason: str


def decide(tick: int, method: str, requests: Mapping[str, Request],
           health: Optional[Health], elapsed: float, *, timeout: float,
           fixed_speed: float, estop: bool = False) -> Optional[Decision]:
    """Return None while waiting, or one decision for this tick.

    Matching uses tick only. The future ROS adapter copies the EgoState
    header to output and measures elapsed time using a steady clock.
    Health.sensor_fault means an explicitly reported camera/LiDAR fault,
    not missing health or an invalid health payload.
    """
    methods = {'proposed': ('zone', 'risk'),
               'aeb': ('zone', 'aeb_baseline'), 'fixed_slow': ('zone',)}
    if method not in methods:
        raise ValueError('method must be proposed, aeb, or fixed_slow')
    if (not math.isfinite(timeout) or timeout <= 0
            or not math.isfinite(elapsed) or elapsed < 0
            or not math.isfinite(fixed_speed) or fixed_speed < 0):
        raise ValueError('invalid timeout, elapsed, or fixed_speed')

    def stop(emergency, kind, reason):
        return Decision(0.0, emergency, 'supervisor', kind, reason)

    if estop:
        return stop(True, 'estop', 'ESTOP')

    current_health = health if health is not None and health.tick == tick else None
    if current_health is not None:
        if not current_health.complete or not current_health.ego_ok:
            return stop(True, 'input_invalid', 'HEALTH_INVALID_OR_EGO_FAULT')
        if current_health.sensor_fault:
            return stop(False, 'sensor_fault', 'SENSOR_FAULT')

    current = {name: requests[name] for name in methods[method]
               if name in requests and requests[name].tick == tick}
    for name, request in current.items():
        if not math.isfinite(request.speed) or request.speed < 0:
            return stop(True, 'input_invalid', 'INVALID_SPEED:' + name)

    missing = [name for name in methods[method] if name not in current]
    if current_health is None:
        missing.append('health')
    if elapsed >= timeout:
        reason = 'INPUT_MISSING:' + ','.join(missing) if missing else 'DEADLINE_EXCEEDED'
        return stop(True, 'timeout', reason)
    if missing:
        return None

    candidates = [(request.speed, name) for name, request in current.items()]
    if method == 'fixed_slow':
        candidates.append((fixed_speed, 'fixed_slow'))
    speed, source = min(candidates)
    emergency = any(request.emergency for request in current.values())
    return Decision(speed, emergency, source, 'normal', 'MIN_ALLOWED_SPEED')
