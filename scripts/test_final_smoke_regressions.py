from pathlib import Path
import sys
import unittest
import tempfile
import json
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT/'src/pp_eval'), str(ROOT/'src/pp_planning'), str(ROOT/'src/pp_tracking')]
from pp_eval.detection_metrics_core import Frame, Truth, Prediction, evaluate
from pp_planning.presentation_yield import TimedObservationYield
from pp_planning.pedestrian_core import Pedestrian, PedestrianPolicy
from pp_planning.risk_core import RiskPolicy
from pp_planning.zone_core import evaluate_zone, Zone
from pp_tracking.pipeline_timing import measure
from final_validation_core import frame_metrics
from final_scenario_review import samples, review
from test_final_scenario_review import raw
from run_final_matrix import prepare
from analyze_pipeline_timing import stats


class ReviewTests(unittest.TestCase):
    def review(self, pixels, bbox):
        return evaluate([Frame(1, 1, (Truth(1, bbox, 10., pixels),),
                               (Prediction((0., 0., 10., 10.)),))])

    def test_visibility_boundary_and_normal_box(self):
        for pixels, eligible in ((39, 0), (40, 1)):
            result = self.review(pixels, (0., 0., 10., 10.))
            self.assertEqual(result['counts_on_complete_frames']['eligible_gt'], eligible)
            self.assertEqual(result['counts_on_complete_frames']['ignored_predictions'], 1-eligible)

    def test_zero_dimensions_never_enter_matching(self):
        for pixels in (1, 39, 40):
            for bbox in ((2., 2., 2., 2.), (2., 0., 2., 10.), (0., 2., 10., 2.)):
                result = self.review(pixels, bbox)
                self.assertEqual(result['counts_on_complete_frames']['eligible_gt'], 0)
                self.assertIn('ZERO_AREA_BOX', result['gt_exclusions'][0]['reasons'])

    def test_errors_remain_errors(self):
        for pixels, bbox in ((None, (0., 0., 1., 1.)), (1, (3., 0., 2., 1.)),
                             (39, (0., 0., float('nan'), 1.)), (1, None)):
            with self.assertRaises(ValueError):
                self.review(pixels, bbox)


class RebindTests(unittest.TestCase):
    def setUp(self):
        policy = PedestrianPolicy(RiskPolicy(4.,1.,2.,2.,2.,2.,1.),1.,.3,.2,3.,50.,.5,.1,2,1.5,.3)
        self.core = TimedObservationYield(policy)
        self.tick = 0

    def person(self, identity, lateral, s=20., velocity=-1.):
        return Pedestrian(identity, s, lateral, 0., velocity, True, 2., 0.)

    def frame(self, people):
        self.tick += 1
        self.core.stamp_ns = 100_000_000_000+self.tick*50_000_000
        return self.core.evaluate(self.tick, 0., 0., 8., people)

    def test_changed_id_releases_from_new_measured_crossing(self):
        self.frame([self.person(1, .5)])
        result = self.frame([self.person(2, .45)])
        self.assertEqual(result.held_ids, (2,))
        self.assertNotIn(1, self.core.last_observed)
        self.frame([self.person(2, -2.)])
        for _ in range(19):
            self.assertEqual(self.frame([]).held_ids, (2,))
        self.assertEqual(self.frame([]).held_ids, ())

    def test_multiple_new_candidates_do_not_migrate(self):
        self.frame([self.person(1, .5)])
        self.frame([self.person(2, .45), self.person(3, .46)])
        self.assertIn(1, self.core.held)
        self.assertEqual(self.core.identity_evidence[0]['basis'], 'AMBIGUOUS_OR_NO_CONTINUATION')

    def test_distant_second_pedestrian_and_discontinuous_motion(self):
        for s, velocity in ((25., -1.), (20., 1.)):
            self.setUp()
            self.frame([self.person(1, .5)])
            self.frame([self.person(2, .45, s, velocity)])
            self.assertIn(1, self.core.held)

    def test_stale_track_and_competing_old_tracks_do_not_migrate(self):
        self.frame([self.person(1, .5)])
        for _ in range(11):self.frame([])
        self.frame([self.person(2, .45)])
        self.assertIn(1, self.core.held)
        self.setUp()
        self.frame([self.person(1, .5), self.person(2, .51)])
        self.frame([self.person(3, .45)])
        self.assertTrue({1, 2}.issubset(self.core.held))

    def test_migration_does_not_invent_opposite_side(self):
        self.frame([self.person(1, .5)])
        self.frame([self.person(2, .45)])
        for _ in range(30):self.assertEqual(self.frame([]).held_ids, (2,))

    def test_lab_new_id_is_initially_unreliable_before_confirmation(self):
        from dataclasses import replace
        self.frame([self.person(1,.5)])
        self.frame([replace(self.person(1,.45),reliable=False)])
        for lateral in (.4,.35,.3):
            self.frame([replace(self.person(2,lateral),reliable=False)])
        self.assertEqual(set(self.core.held),{1,2})
        self.assertEqual(self.frame([self.person(2,.25)]).held_ids,(2,))
        self.frame([self.person(2,-2.)])
        for _ in range(19):self.assertEqual(self.frame([]).held_ids,(2,))
        self.assertEqual(self.frame([]).held_ids,())

    def test_logged_position_churn_continuation_with_velocity_uncertainty(self):
        from dataclasses import replace
        # Rounded sensor positions at s2fix ticks1271/1275 and11916/11919.
        # This is a log-derived unit fixture, not raw ObjectArray replay.
        for oldxy,newxy,oldv,newv,steps in (
                ((34.422,55.969),(34.312,56.464),(1.,2.04),(-.72,4.04),4),
                ((34.170,60.380),(34.135,60.493),(.5,4.06),(-.4,.78),3)):
            self.setUp()
            def observation(identity,xy,v):
                return Pedestrian(identity,xy[0],62.-xy[1],v[0],-v[1],True,2.,0.)
            self.frame([observation(1,oldxy,oldv)])
            for _ in range(steps-1):self.frame([replace(observation(2,newxy,newv),reliable=False)])
            self.assertEqual(self.frame([observation(2,newxy,newv)]).held_ids,(2,))


class CaptureTests(unittest.TestCase):
    def test_single_buffer_path_covers_all_lower_limit_boundaries(self):
        for kind in (0, 1, 2):
            result=evaluate_zone(95.,[Zone(kind,100.,150.,8.33)],
                default_limit=12.,decel=2.,buffer_distance=5.)
            self.assertEqual(result.requested_speed,8.33)

    def test_actual_front_speed_fails_before_center_entry(self):
        rr=raw()
        for r in rr:r['ego_front_route_s']=r['route_s']+2.4
        rr[7]['speed']=8.5  # front at 10.4m; center still outside
        scene=dict(id='S1',zones=[dict(type='SCHOOL_ZONE',s_start=10.,s_end=40.,speed_limit=8.33)])
        result=review(samples(rr),[],[],scene,{})
        self.assertIn(8,result['schools'][0]['front_inside_over_30_ticks'])
        self.assertFalse(result['schools'][0]['front_speed_criterion_passed'])
        for r in rr:r.pop('ego_front_route_s')
        self.assertIsNone(review(samples(rr),[],[],scene,{})['schools'][0]['front_speed_criterion_passed'])

    def test_front_vertices_project_in_ros_axes(self):
        row=dict(tick=1,stamp_ns=1,_route_xy=[(0.,0.),(0.,20.)])
        receipt=dict(tick=1,stamp_ns=1,start_ns=10,end_ns=20,command_received=True,pedestrians=[],
                     ego=dict(front_face=[[0.,-12.4,0.],[1.,-12.4,0.]]))
        self.assertAlmostEqual(frame_metrics(row,receipt)['ego_front_route_s'],12.4)

    def test_batch_crossing_override_preserves_originals(self):
        original=(ROOT/'scenarios/s2_parked_crossing.yaml').read_bytes()
        with tempfile.TemporaryDirectory() as folder:
            result=prepare(Path(folder)/'batch','comparison',[1],1,cross_distance=10.,crossing_end_spacing=.75)
            self.assertEqual(len(result['entries']),48)
            import yaml
            scene=yaml.safe_load((Path(folder)/'batch/scenarios/s2_8_seed1.yaml').read_text())
            self.assertEqual(scene['pedestrian']['cross_distance'],10.)
            consecutive=yaml.safe_load((Path(folder)/'batch/scenarios/s7_seed1.yaml').read_text())
            self.assertEqual([p['cross_distance'] for p in consecutive['pedestrians']],[10.75,10.])
        self.assertEqual(original,(ROOT/'scenarios/s2_parked_crossing.yaml').read_bytes())

    def test_timing_opt_in_keeps_result_and_exception(self):
        @measure('test')
        def action(tick):return tick+1
        with patch.dict('os.environ',{'TROY_PIPELINE_TIMING_DIR':''}):
            self.assertEqual(action(1),2)
        with tempfile.TemporaryDirectory() as folder:
            with patch.dict('os.environ',{'TROY_PIPELINE_TIMING_DIR':folder}):
                self.assertEqual(action(2),3)
            record=json.loads(next(Path(folder).glob('*.jsonl')).read_text())
            self.assertEqual(record['tick'],2)
            self.assertGreaterEqual(record['elapsed_ms'],0.)
        self.assertEqual(stats([1.,2.,3.])['n'],3)
        self.assertEqual(stats([1.,2.,3.])['p50'],2.)


if __name__ == '__main__':unittest.main()
