"""Pure state machine; the caller supplies fresh per-tick core decisions.

sim_time is EgoState stamp time, not the steady-clock response deadline.
reset is a one-update event. No ROS messages or timers are created here.
"""

from dataclasses import dataclass
import math
from typing import Optional
from pp_tracking.pipeline_timing import measure

from .supervisor_core import Decision


@dataclass(frozen=True)
class StateOutput:
    mode: str
    target: Optional[Decision]
    reason: str
    reset_accepted: bool = False


class SupervisorState:
    def __init__(self, *, v_stop: float, t_hold: float, max_sample_gap: float):
        if (not math.isfinite(v_stop) or v_stop < 0
                or not math.isfinite(t_hold) or t_hold <= 0
                or not math.isfinite(max_sample_gap) or max_sample_gap <= 0):
            raise ValueError('invalid stop parameters')
        self.v_stop = v_stop
        self.t_hold = t_hold
        self.max_sample_gap = max_sample_gap
        self.mode = 'NORMAL'
        self.latched = False
        self.hard_brake = False
        self.cause = ''
        self.cause_kind = ''
        self.stopped_since = None
        self.last_time = None
        self.release_time = None

    def _latch(self, emergency, reason, kind):
        if not self.latched:
            self.mode = 'MRM'
            self.stopped_since = None
            self.release_time = None
        if not self.latched or (emergency and not self.hard_brake) or kind == 'estop':
            self.cause, self.cause_kind = reason, kind
        self.latched = True
        self.hard_brake = self.hard_brake or emergency

    def _stop_output(self, reason, *, urgent=False, accepted=False):
        target = Decision(0.0, self.hard_brake or urgent, 'supervisor',
                          self.cause_kind or 'reset_hold', reason)
        return StateOutput(self.mode, target, reason, accepted)

    @measure('supervisor.state_compute')
    def update(self, decision, *, speed, sim_time, estop=False,
               reset=False, normal_mode='NORMAL'):
        if normal_mode not in ('NORMAL', 'SCHOOL_ZONE'):
            raise ValueError('invalid normal_mode')
        valid_observation = (math.isfinite(speed) and math.isfinite(sim_time)
                             and sim_time >= 0)
        if estop:
            self._latch(True, 'ESTOP', 'estop')
        if not valid_observation:
            self._latch(True, 'INVALID_OBSERVATION', 'input_invalid')
            self.stopped_since = None
            self.mode = 'MRM'
            reason = self.cause + ('; RESET_REJECTED:INVALID_OBSERVATION' if reset else '')
            return self._stop_output(reason)

        gap = None if self.last_time is None else sim_time - self.last_time
        if gap is not None and gap < 0:
            self._latch(True, 'TIME_REVERSED', 'input_invalid')
            self.stopped_since = None
            self.mode = 'MRM'
        self.last_time = sim_time

        if decision is not None:
            if not math.isfinite(decision.speed) or decision.speed < 0:
                self._latch(True, 'INVALID_DECISION', 'input_invalid')
            elif decision.kind != 'normal':
                emergency = decision.emergency or decision.kind != 'sensor_fault'
                self._latch(emergency, decision.reason, decision.kind)

        if not self.latched:
            self.mode = normal_mode
            self.stopped_since = None
            if self.release_time is not None:
                if sim_time <= self.release_time:
                    return self._stop_output('RESET_ACCEPTED_WAIT_NEXT_TICK')
                self.release_time = None
            reason = 'RESET_IGNORED:NOT_LATCHED' if reset else 'READY'
            return StateOutput(self.mode, decision, reason)

        if gap is not None and (gap < 0 or gap > self.max_sample_gap):
            self.stopped_since = None
            self.mode = 'MRM'
        if abs(speed) > self.v_stop:
            self.stopped_since = None
            self.mode = 'MRM'
        else:
            if self.stopped_since is None:
                self.stopped_since = sim_time
            if sim_time - self.stopped_since >= self.t_hold:
                self.mode = 'MRC'

        urgent = decision is not None and decision.emergency
        if reset:
            if estop:
                rejected = 'ESTOP_ACTIVE'
            elif self.mode != 'MRC':
                rejected = 'NOT_STOPPED'
            elif (decision is None or decision.kind != 'normal'
                  or not math.isfinite(decision.speed) or decision.speed < 0
                  or decision.emergency):
                rejected = 'INPUTS_NOT_READY_OR_EMERGENCY'
            else:
                self.latched = False
                self.hard_brake = False
                self.cause = self.cause_kind = ''
                self.stopped_since = None
                self.release_time = sim_time
                self.mode = normal_mode
                return self._stop_output('RESET_ACCEPTED_WAIT_NEXT_TICK', accepted=True)
            return self._stop_output(self.cause + '; RESET_REJECTED:' + rejected,
                                     urgent=urgent)
        return self._stop_output(self.cause, urgent=urgent)
