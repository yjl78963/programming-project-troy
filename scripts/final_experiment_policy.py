"""Fixed, auditable experiment definitions; model screening is not physical calibration."""
import math

DECISIONS={
 'schema':'troy.final.decisions.v2',
 's7':{'active':'s7_consecutive_final_restart.yaml','restart_threshold_mps':.2,
       'legacy':'s7_consecutive.yaml','legacy_threshold_mps':1.,
       'reason':'Demonstrate actual restart before second child; retain completed first crossing, positive front gap, hidden entry and settle ticks.'},
 'entry_speed':{'definition':'first recorded ego speed at scenario_start, after explicit initial velocity setup',
                'absolute_tolerance_mps':.15,'relative_tolerance':.05},
 'feasibility':{'reaction_time_s':1.,'a_brake_mps2':4.,'stop_margin_m':2.,
   'definition':'Declared stopping-model screen at pedestrian trigger. Not a claim that collision is unavoidable; passing-before-crossing and actual braking physics remain separate.',
   'physical_calibration_verified':False,'unavoidable_exclusions':[]},
 'response_recovery_ticks':5,
 'clearance':{'enabled':True,'positive_frames':5,'window':'behind candidate far edge','empty_or_missing_is_not_clear':True},
 'aeb_path_model':'bounded_swept',
 'wire':{'schema_change':False,'uncertain_object':'confidence=0 and num_points=0; coordinates retained, velocity invalid',
         'consumer_action':'AEB known stop; Risk invalid-input stop through Supervisor. Encoded zero velocity is never reliable stationary motion',
         'control_qos':'reliable/keep_last5','sensor_qos':'best_effort; same-host SHM',
         'reset':'manual supervisor reset only; no expiry-only pedestrian release'},
}

def entry_check(requested,actual):
    if requested is None:return {'required':False,'within_band':None}
    if any(not math.isfinite(v) or v<0 for v in (requested,actual)):raise ValueError('INVALID_ENTRY_SPEED')
    tolerance=max(.15,.05*requested)
    return dict(required=True,requested_mps=requested,measured_mps=actual,tolerance_mps=tolerance,
                within_band=abs(actual-requested)<=tolerance)

def stopping_screen(speed,distance):
    if any(not math.isfinite(v) or v<0 for v in (speed,distance)):raise ValueError('INVALID_SCREEN_INPUT')
    model=DECISIONS['feasibility']
    required=speed*model['reaction_time_s']+speed*speed/(2*model['a_brake_mps2'])+model['stop_margin_m']
    return dict(required_stopping_distance_m=required,available_front_gap_m=distance,
        sufficient_under_declared_model=distance>=required,
        classification='stopping_distance_sufficient' if distance>=required else 'stopping_distance_insufficient',
        collision_unavoidable=None,physical_calibration_verified=False)
