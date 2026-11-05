"""Pure sensor/ego health checks; no ROS callbacks or clock reads here.

The ROS adapter must map sensor stamps to ego ticks and supply receive
latency measured on the same clock as the sensor stamp. Monotonic receipt
times are used only for heartbeat age, never subtracted from ROS stamps.
"""

from dataclasses import dataclass
import math
from typing import Mapping, Optional, Tuple


@dataclass(frozen=True)
class Sample:
    tick: int
    received_at: float
    delay: float


@dataclass(frozen=True)
class SensorCheck:
    name: str
    ok: bool
    ticks_since_last: int
    delay: float
    current_tick: bool
    reason: str


@dataclass(frozen=True)
class HealthReport:
    tick: int
    sensors: Tuple[SensorCheck, ...]
    ego_state_ok: bool
    ego_reason: str

    @property
    def all_ok(self):
        return self.ego_state_ok and all(s.ok for s in self.sensors)


def evaluate_health(*, tick: int, samples: Mapping[str, Optional[Sample]],
                    ego_received_at: Optional[float], now: float,
                    missing_limit: int, delay_limit: float, sensor_timeout: float,
                    ego_timeout: float, required_sensors: Tuple[str, ...]) -> HealthReport:
    if type(tick) is not int or tick < 0 or not math.isfinite(now) or now < 0:
        raise ValueError('invalid tick or monotonic now')
    if type(missing_limit) is not int or missing_limit <= 0:
        raise ValueError('missing_limit must be a positive integer')
    if any(not math.isfinite(v) or v <= 0
           for v in (delay_limit, sensor_timeout, ego_timeout)):
        raise ValueError('time limits must be finite and positive')
    if (not required_sensors or len(set(required_sensors)) != len(required_sensors)
            or any(not isinstance(s, str) or not s for s in required_sensors)):
        raise ValueError('required_sensors must contain unique nonempty names')

    if ego_received_at is None:
        ego_ok, ego_reason = False, 'EGO_NOT_RECEIVED'
    elif not math.isfinite(ego_received_at) or not 0 <= ego_received_at <= now:
        ego_ok, ego_reason = False, 'EGO_INVALID_TIME'
    elif now - ego_received_at >= ego_timeout:
        ego_ok, ego_reason = False, 'EGO_TIMEOUT'
    else:
        ego_ok, ego_reason = True, 'OK'

    results = []
    for name in required_sensors:
        sample = samples.get(name)
        if sample is None:
            results.append(SensorCheck(name, False, 0, math.nan, False, 'NOT_RECEIVED'))
            continue
        if type(sample.tick) is not int or not 0 <= sample.tick <= tick:
            results.append(SensorCheck(name, False, 0, math.nan, False, 'INVALID_TICK'))
            continue
        missing = min(tick - sample.tick, 2**32 - 1)
        current = sample.tick == tick
        if (not math.isfinite(sample.received_at) or not 0 <= sample.received_at <= now
                or not math.isfinite(sample.delay) or sample.delay < 0):
            results.append(SensorCheck(name, False, missing, math.nan,
                                       current, 'INVALID_TIME'))
            continue
        failures = []
        if missing >= missing_limit:
            failures.append('MISSING_TICKS')
        if sample.delay >= delay_limit:
            failures.append('DELAY_LIMIT')
        if now - sample.received_at >= sensor_timeout:
            failures.append('SENSOR_TIMEOUT')
        reason = '|'.join(failures) if failures else ('OK' if current else 'MISSING_GRACE')
        results.append(SensorCheck(name, not failures, missing,
                                   sample.delay, current, reason))
    return HealthReport(tick, tuple(results), ego_ok, ego_reason)
