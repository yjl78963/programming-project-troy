"""Positive-observation release and S7 restart boundaries; no CARLA dynamics."""
from dataclasses import replace
from pathlib import Path
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from pp_planning.presentation_yield import TimedObservationYield
from pp_planning.pedestrian_core import Pedestrian,PedestrianPolicy
from pp_planning.risk_core import RiskPolicy
from pp_planning.risk_integration import Frame,ZoneData
from pp_planning.occlusion_creep import CreepCoordinator
from pp_planning.occlusion_core import Candidate

POLICY=PedestrianPolicy(RiskPolicy(4.,1.,2.,2.,2.,2.,1.),
    1.,.3,.2,3.,50.,.5,.1,2,1.5,.3)


def person(identifier=1,lateral=1.,vl=-1.,s=57.,reliable=True):
    return Pedestrian(identifier,s,lateral,0.,vl,reliable,2.,0.)


class RestartBoundaryTests(unittest.TestCase):
    def setUp(self):
        self.core=TimedObservationYield(POLICY);self.tick=0

    def frame(self,people=()):
        self.tick+=1;self.core.stamp_ns=10**11+self.tick*50_000_000
        return self.core.evaluate(self.tick,54.,0.,8.,people)

    def clear_started(self):
        self.frame([person()])
        self.frame([person(lateral=-2.)])

    def test_one_shot_iterators_keep_clearance_evidence(self):
        self.frame(iter([person()]))
        self.frame(iter([person(lateral=-2.)]))
        for _ in range(19):
            self.assertEqual(self.frame(iter(())).held_ids,(1,))
        self.assertEqual(self.frame(iter(())).held_ids,())

    def test_backward_tick_interrupts_one_second_streak(self):
        self.clear_started()
        for _ in range(18):self.frame()
        result=self.core.evaluate(self.tick-1,54.,0.,8.,())
        self.assertFalse(result.valid)
        self.assertEqual(self.frame().held_ids,(1,))
        self.assertEqual(self.frame().held_ids,(1,))
        for _ in range(18):self.assertEqual(self.frame().held_ids,(1,))
        self.assertEqual(self.frame().held_ids,())

    def test_invalid_tick_interrupts_streak_without_raising(self):
        for invalid in ('old',False,-1,2**64):
            self.setUp();self.clear_started()
            for _ in range(18):self.frame()
            result=self.core.evaluate(invalid,54.,0.,8.,())
            self.assertFalse(result.valid)
            self.assertEqual(self.frame().held_ids,(1,))
            self.assertEqual(self.frame().held_ids,(1,))

    def test_context_invalidation_clears_last_release_diagnostics(self):
        self.clear_started()
        for _ in range(20):self.frame()
        self.assertEqual(self.core.released_ids,(1,))
        self.core.invalidate_context()
        self.assertEqual(self.core.released_ids,())

    def test_first_clearance_does_not_release_second_visible_person(self):
        self.clear_started()
        for _ in range(19):self.frame()
        result=self.frame([person(2,lateral=0.)])
        self.assertEqual(result.held_ids,(2,))
        self.assertEqual(result.v_allowed,0.)
        self.assertEqual(self.core.released_ids,(1,))
        self.assertNotEqual(result.reason,'TRACK_NOT_REOBSERVED')

    def test_iterator_conversion_failure_is_not_an_empty_frame(self):
        def broken():
            yield person()
            raise TypeError('malformed iterable fixture')
        result=self.frame(broken())
        self.assertFalse(result.valid)
        self.assertEqual(result.v_allowed,0.)

    def test_invalid_stamp_does_not_poison_next_valid_clock(self):
        self.clear_started()
        for stamp in ('bad',None,0):
            self.core.stamp_ns=stamp
            self.tick+=1
            self.core.evaluate(self.tick,54.,0.,8.,())
            self.assertEqual(self.frame().held_ids,(1,))

    def test_crossed_stationary_person_with_inward_velocity_noise_releases(self):
        self.frame([person()])
        for index in range(21):
            result=self.frame([person(lateral=-3.3,vl=.02 if index%2 else -.02)])
        self.assertFalse(result.held_ids)

    def test_near_edge_or_actual_return_does_not_release(self):
        for lateral,velocity in ((-1.6,.02),(-3.3,.7)):
            self.setUp();self.frame([person()])
            for _ in range(30):result=self.frame([person(lateral=lateral,vl=velocity)])
            self.assertEqual(result.held_ids,(1,))

    def test_no_last_positive_position_never_releases_on_timeout(self):
        self.frame([person()])
        for _ in range(100):
            self.assertEqual(self.frame().held_ids,(1,))

    def test_reentered_first_person_resets_clearance(self):
        self.clear_started()
        for _ in range(19):self.frame()
        self.assertEqual(self.frame([person(lateral=0.)]).held_ids,(1,))
        for _ in range(40):
            self.assertEqual(self.frame().held_ids,(1,))

    def test_invalid_objects_break_streak(self):
        self.clear_started()
        for _ in range(18):self.frame()
        self.assertFalse(self.frame([person(),person()]).valid)
        self.assertEqual(self.frame().held_ids,(1,))
        self.assertEqual(self.frame().held_ids,(1,))

    def test_two_children_keep_occlusion_cap_after_each_release(self):
        core=CreepCoordinator(POLICY.braking,POLICY,creep_speed=1.)
        core.pedestrians=TimedObservationYield(POLICY)
        tick=0
        def step(people=(),speed=0.):
            nonlocal tick
            tick+=1;core.pedestrians.stamp_ns=10**11+tick*50_000_000
            zone=Frame(tick,ZoneData(8.,(Candidate(7,52.,58.,.4),),3.),True)
            return core.evaluate(tick,54.,speed,zone,Frame(tick,tuple(people),True),
                                 Frame(tick,False,True),sensor=Frame(tick,False,True))
        self.assertEqual(step([person()]).v_allowed,0.)
        step([person(lateral=-2.)])
        for _ in range(19):self.assertEqual(step().v_allowed,0.)
        self.assertEqual(step().v_allowed,1.)
        self.assertEqual(step(speed=.3).v_allowed,1.)
        result=step([person(2,lateral=0.)],speed=.3)
        self.assertEqual(result.v_allowed,0.)
        self.assertEqual(core.pedestrians.held.keys(),{2})
        step([person(2,lateral=-2.)])
        for _ in range(19):self.assertEqual(step().v_allowed,0.)
        self.assertEqual(step().v_allowed,1.)


class ScenarioRestartTriggerTests(unittest.TestCase):
    def setup_scenario(self,threshold,previous_done=True):
        from types import SimpleNamespace as NS
        sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'src/pp_bridge'))
        from pp_bridge.scenario import ParkedCrossing
        point=lambda:NS(x=0.,y=0.,z=0.)
        actor=NS(id=8,get_location=point,apply_control=lambda control:None)
        value=ParkedCrossing.__new__(ParkedCrossing)
        value.tag='synthetic';value.log=NS(info=lambda text:None)
        value.carla=NS(WalkerControl=lambda **kw:NS(**kw))
        value.peds=[
            dict(cfg=dict(speed=2.),cross_s=57.,enter=False,triggered=True,stopped=previous_done,
                 walker=NS(get_location=point,apply_control=lambda control:None),
                 walk_start=point(),cross_dir=NS(x=0.,y=1.,z=0.)),
            dict(cfg=dict(trigger_distance=10.,min_ego_speed=threshold,speed=2.),
                 cross_s=57.,enter=True,entered_tick=1,triggered=False,stopped=False,
                 walker=actor,cross_dir=NS(x=0.,y=1.,z=0.))]
        return value

    def test_official_one_mps_gate_does_not_trigger_at_observed_taper_speed(self):
        value=self.setup_scenario(1.)
        self.assertEqual(value.update(10,1.,56.,.76),[])
        self.assertFalse(value.peds[1]['triggered'])
        self.assertEqual(value.update(11,1.05,56.,1.),[(8,1.)])

    def test_explicit_point_two_trial_triggers_after_actual_restart(self):
        value=self.setup_scenario(.2)
        self.assertEqual(value.update(10,1.,56.,.1),[])
        self.assertEqual(value.update(11,1.05,56.,.3),[(8,1.)])

    def test_trial_still_requires_first_crossing_and_positive_gap(self):
        value=self.setup_scenario(.2,False)
        self.assertEqual(value.update(10,1.,56.,.3),[])
        value=self.setup_scenario(.2)
        self.assertEqual(value.update(10,1.,57.1,.3),[])



if __name__=='__main__':
    unittest.main(verbosity=2)
