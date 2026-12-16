import unittest
from final_experiment_policy import entry_check,stopping_screen,DECISIONS
from run_final_matrix import scenes
import yaml
from pathlib import Path

class FinalPolicyTests(unittest.TestCase):
    def test_entry_speed_uses_measured_tolerance(self):
        self.assertTrue(entry_check(6.,5.9)['within_band'])
        self.assertFalse(entry_check(6.,4.2)['within_band'])
        self.assertFalse(entry_check(0.,.3)['within_band'])

    def test_insufficient_stopping_distance_is_not_called_unavoidable_collision(self):
        result=stopping_screen(8.,4.5)
        self.assertFalse(result['sufficient_under_declared_model'])
        self.assertIsNone(result['collision_unavoidable'])
        self.assertTrue(stopping_screen(1.,4.5)['sufficient_under_declared_model'])

    def test_grid_initial_speed_is_explicit_and_school_limit_unchanged(self):
        cases=scenes('grid')
        self.assertEqual(len(cases),30)
        for _,scene in cases:
            self.assertIn(scene['initial_ego_speed_mps'],(4.17,6.,8.33))
            self.assertEqual(scene['zones'][0]['speed_limit'],8.33)

    def test_original_creep_grid_and_unoccluded_reference_exist(self):
        cases=scenes('creep')
        self.assertEqual(len(cases),17)
        occupied=[s for _,s in cases if s['id']=='S2']
        self.assertEqual(len(occupied),12)
        self.assertEqual({s['pedestrian']['trigger_distance'] for s in occupied},{2.,3.,4.5})
        self.assertEqual({s['experiment']['creep_speed_mps'] for s in occupied},{1.,1.5,2.,3.})
        self.assertTrue(all(s['route']['ego_offset']==.5 for _,s in cases))
        self.assertEqual(sum('occluder' not in s for _,s in cases),1)

    def test_final_S7_is_named_revision_and_legacy_preserved(self):
        root=Path(__file__).resolve().parents[1]
        original=yaml.safe_load((root/'scenarios/s7_consecutive.yaml').read_text())
        final=yaml.safe_load((root/'scenarios/s7_consecutive_final_restart.yaml').read_text())
        self.assertEqual(original['pedestrians'][1]['min_ego_speed'],1.)
        self.assertEqual(final['pedestrians'][1]['min_ego_speed'],.2)
        self.assertTrue(final['pedestrians'][1]['after_previous'])
        self.assertTrue(final['pedestrians'][1]['enter_after_previous'])


    def test_geometry_ID_matching_is_not_numeric_ID_equality(self):
        from final_candidate_geometry import compare_geometry
        a=[dict(id=7,s_start=52.,s_end=58.,lateral_gap=1.5)]
        b=[dict(id=999,s_start=52.2,s_end=58.1,lateral_gap=1.4)]
        self.assertTrue(compare_geometry(a,b)[0]['within_1m'])
        b[0]['s_start']=49.
        self.assertFalse(compare_geometry(a,b)[0]['within_1m'])

    def test_final_revision_uses_actual_scenario_trigger(self):
        import sys
        sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/pp_planning/test'))
        from test_yield_restart import ScenarioRestartTriggerTests
        scene=ScenarioRestartTriggerTests().setup_scenario(.2)
        self.assertEqual(scene.update(10,1.,56.,.76),[(8,1.)])

    def test_initial_velocity_is_applied_identically_before_run(self):
        import sys
        from types import SimpleNamespace as NS
        sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/pp_bridge'))
        from pp_bridge.scenario import initialize_scenario_velocity
        values=[]
        ego=NS(get_transform=lambda:NS(get_forward_vector=lambda:NS(x=0.,y=1.,z=0.)),
            apply_control=lambda value:values.append(('control',value)),
            set_target_velocity=lambda value:values.append(('velocity',value)))
        controller=NS(reset=lambda speed:values.append(('reset',speed)))
        carla=NS(VehicleControl=lambda **kw:NS(**kw),Vector3D=lambda **kw:NS(**kw))
        initialize_scenario_velocity(ego,controller,carla,dict(initial_ego_speed_mps=6.))
        self.assertEqual(values[1][1].y,6.);self.assertEqual(values[2],('reset',6.))
        with self.assertRaises(ValueError):
            initialize_scenario_velocity(ego,controller,carla,dict(initial_ego_speed_mps=True))

if __name__=='__main__':unittest.main()
