"""Stopped, current-frame recovery window; no timeout can authorize motion."""
from collections import deque
import math


class ObservationRecovery:
    def __init__(self, window=50, ratio=.8, tail=3, seconds=2.45, stopped_speed=.1):
        if (type(window) is not int or window < 2 or window > 1000
                or type(tail) is not int or not 2 <= tail <= window
                or type(ratio) not in (int, float) or not math.isfinite(ratio) or not .8 <= ratio <= 1.
                or type(seconds) not in (int, float) or not math.isfinite(seconds) or seconds <= 0
                or type(stopped_speed) not in (int, float) or not math.isfinite(stopped_speed)
                or not 0 <= stopped_speed <= .1):
            raise ValueError('INVALID_OBSERVATION_RECOVERY')
        self.window, self.required = window, math.ceil(window*ratio)
        self.tail, self.seconds, self.stopped_speed = tail, seconds, stopped_speed
        self.samples = deque(maxlen=window)
        self.active, self.last_key, self.clear_tail = False, None, 0

    def update(self, tick, stamp_ns, speed, *, hold, complete, emergency=False):
        key = (tick, stamp_ns)
        if self.last_key is not None and (tick <= self.last_key[0] or stamp_ns <= self.last_key[1]):
            return self.active
        continuous = (self.last_key is not None and tick == self.last_key[0]+1
                      and 0 < stamp_ns-self.last_key[1] <= 250_000_000)
        self.last_key = key
        if hold:
            self.active = True
        if not self.active:
            return False
        stopped = type(speed) in (int, float) and math.isfinite(speed) and 0 <= speed <= self.stopped_speed
        if not continuous or not stopped:
            self.samples.clear()
            self.clear_tail = 0
        if not stopped:
            return True
        healthy = complete and not hold and not emergency
        self.samples.append((stamp_ns, bool(healthy)))
        self.clear_tail = self.clear_tail+1 if healthy else 0
        span = (self.samples[-1][0]-self.samples[0][0])/1e9
        if (len(self.samples) == self.window and self.healthy >= self.required
                and self.clear_tail >= self.tail and span >= self.seconds and healthy):
            self.active = False
            self.samples.clear()
            self.clear_tail = 0
        return self.active

    @property
    def healthy(self):
        return sum(good for _, good in self.samples)

    def evidence(self):
        return f'window={len(self.samples)}/{self.window};healthy={self.healthy}/{self.required};tail={self.clear_tail}/{self.tail}'
