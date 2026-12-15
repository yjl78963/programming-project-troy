import sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/pp_planning'))
from pp_planning.risk_integration import RiskCoordinator,Frame,ZoneData,ObservationHold

class HoldCoreTests(unittest.TestCase):
    def test_hold_is_not_free_and_keeps_memory(self):
        from pp_planning.pedestrian_core import Pedestrian,PedestrianPolicy
        from pp_planning.risk_core import RiskPolicy
        b=RiskPolicy(4.,1.,2.,2.,2.,2.,1.)
        p=PedestrianPolicy(b,1.,.3,.2,3.,50.,.5,.1,2,1.5,.3)
        core=RiskCoordinator(b,p)
        def step(tick,data,speed=0.):
            return core.evaluate(tick,30.,speed,Frame(tick,ZoneData(8.,(),3.),True),
                Frame(tick,data,True),Frame(tick,False,True),sensor=Frame(tick,False,True))
        step(1,(Pedestrian(1,35.,0.,0.,0.,True,2.,0.),))
        for tick in range(2,30):
            r=step(tick,ObservationHold('DEPTH_SPREAD_TOO_LARGE'))
            self.assertTrue(r.request_ready);self.assertFalse(r.inputs_complete)
            self.assertEqual(r.v_allowed,0.);self.assertEqual(core.pedestrians.held.keys(),{1})
            self.assertNotEqual(r.decision,'FREE')
        self.assertTrue(step(30,ObservationHold('HOLD'),speed=4.).emergency)
        self.assertEqual(step(31,()).v_allowed,0.)

if __name__=='__main__':unittest.main()
