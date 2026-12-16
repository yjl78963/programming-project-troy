"""Per-frame response-loss budget. Decisions remain stops throughout the grace."""
import math


class ResponseGrace:
    def __init__(self, ticks=10, seconds=.5, max_gap=.25, recovery_ticks=1):
        if (type(ticks) is not int or not 1 <= ticks <= 10
                or not math.isfinite(seconds) or not 0 < seconds <= .5
                or not math.isfinite(max_gap) or max_gap <= 0
                or type(recovery_ticks) is not int or not 1 <= recovery_ticks <= 5):
            raise ValueError('INVALID_RESPONSE_GRACE_POLICY')
        self.recovery_ticks = recovery_ticks
        self.limit = ticks
        self.duration_ns = round(seconds*1e9)
        self.max_gap_ns = round(max_gap*1e9)
        self.reset()

    def reset(self):
        self.count = 0
        self.healthy_count = 0
        self.first_ns = None
        self.last_key = None
        self.status = 'ready'

    def _valid_next(self, tick, stamp):
        if type(tick) is not int or type(stamp) is not int or tick < 0 or stamp <= 0:
            return False
        return self.last_key is None or (tick == self.last_key[0]+1
                and 0 < stamp-self.last_key[1] <= self.max_gap_ns)

    def missing(self, tick, stamp):
        if self.status in ('expired','invalid'):
            return self.status
        if self.last_key == (tick,stamp):
            return self.status
        if not self._valid_next(tick,stamp):
            self.status = 'invalid'
            return self.status
        if self.first_ns is None:
            self.first_ns = stamp
        self.healthy_count = 0
        self.count += 1
        self.last_key = tick,stamp
        self.status = ('expired' if self.count > self.limit or stamp-self.first_ns >= self.duration_ns else 'hold')
        return self.status

    def ready(self, tick, stamp):
        if self.status in ('expired','invalid'):
            return self.status
        if self.last_key == (tick,stamp):
            return self.status
        if self.count and not self._valid_next(tick,stamp):
            self.status = 'invalid'
            return self.status
        if self.first_ns is not None and stamp-self.first_ns > self.duration_ns:
            self.status = 'expired'
            return self.status
        recovered = bool(self.count)
        # Simulated duration bounds each uninterrupted loss burst. The missing
        # tick budget spans bursts until enough consecutive valid frames arrive.
        self.first_ns = None
        self.last_key = tick,stamp
        if recovered:
            self.healthy_count += 1
            if self.healthy_count < self.recovery_ticks:
                self.status = 'recovering'
                return self.status
        self.count = 0
        self.healthy_count = 0
        self.status = 'recovered' if recovered else 'ready'
        return self.status
