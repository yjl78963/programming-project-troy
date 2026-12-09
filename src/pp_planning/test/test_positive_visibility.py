import unittest
import numpy as np
from pp_planning.lidar_visibility import RayClearance
from pp_planning.occlusion_core import Candidate
from pp_planning.occlusion_creep import CreepCoordinator
from pp_planning.risk_core import RiskPolicy
from pp_planning.pedestrian_core import PedestrianPolicy,Pedestrian
from pp_planning.risk_integration import Frame,ZoneData

ROUTE=((0.,0.),(100.,0.))
CANDIDATE=Candidate(1,4.,10.,1.)

def rays():
    _,_,_,targets=RayClearance.geometry(ROUTE,CANDIDATE,1.,0.)
    emitter=np.array([0.,0.,2.])
    result=[]
    for local in targets:
        target=local+[10.5,0.,0.]
        factor=15.5/target[0]
        if target[2]<2.:factor=min(factor,2./(2.-target[2]))
        result.append(emitter+factor*(target-emitter))
    return np.array(result)

class PositiveVisibilityTests(unittest.TestCase):
    def step(self,model,tick,cloud=None,candidate=CANDIDATE):
        return model.step(tick,100_000_000_000+tick*50_000_000,ROUTE,(candidate,),
                          rays() if cloud is None else cloud,[0.,0.,2.],0.,0.,1.)

    def test_requires_five_positive_frames_then_clears(self):
        model=RayClearance()
        for tick in range(1,5):self.assertFalse(self.step(model,tick)[0])
        ids,reports=self.step(model,5)
        self.assertEqual(ids,{1});self.assertEqual(reports['1']['coverage'],1.)

    def test_missing_rays_or_occupied_window_revoke_evidence(self):
        for bad in (np.zeros((0,3)),np.full((3,3),np.nan),
                    np.vstack((rays(),[11.,0.,1.]))):
            model=RayClearance()
            for tick in range(1,6):self.step(model,tick)
            self.assertFalse(self.step(model,6,bad)[0])
            self.assertFalse(self.step(model,7)[0])

    def test_gap_duplicate_and_geometry_change_reset_confirmation(self):
        model=RayClearance()
        for tick in range(1,5):self.step(model,tick)
        self.assertFalse(self.step(model,6)[0])
        self.assertFalse(self.step(model,6)[0])
        self.assertFalse(self.step(model,7,candidate=Candidate(1,4.,10.5,1.))[0])

    def test_blocked_corridor_can_never_be_cleared(self):
        model=RayClearance()
        for tick in range(1,9):ids,_=self.step(model,tick,candidate=Candidate(1,4.,10.,0.))
        self.assertFalse(ids)

    def test_sparse_coverage_is_not_empty_space(self):
        model=RayClearance()
        for tick in range(1,9):ids,_=self.step(model,tick,rays()[:10])
        self.assertFalse(ids)

    def test_clearance_does_not_release_a_pedestrian(self):
        braking=RiskPolicy(4.,1.,2.,2.,2.,2.,1.)
        pedestrian=PedestrianPolicy(braking,1.,.3,.2,3.,50.,.5,.1,2,1.5,.3)
        core=CreepCoordinator(braking,pedestrian,creep_speed=1.)
        result=core.evaluate(1,8.,.5,Frame(1,ZoneData(8.,(Candidate(1,4.,10.,1.,True),),3.),True),
            Frame(1,(Pedestrian(7,10.,0.,0.,0.,True,0.,0.),),True),Frame(1,False,True))
        self.assertEqual(result.v_allowed,0.);self.assertEqual(result.decision,'PEDESTRIAN_YIELD')

if __name__=='__main__':unittest.main()
