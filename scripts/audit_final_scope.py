#!/usr/bin/env python3
"""Audit resolved local scope and frozen experiment definitions before packaging."""
import argparse,hashlib,json
from pathlib import Path
import yaml
from run_final_matrix import scenes,ROOT
from final_experiment_policy import DECISIONS,entry_check,stopping_screen
import run_final_carla_validation as capture

def audit_scope():
    runtime=json.loads((ROOT/'src/pp_bringup/config/final_validation_runtime.json').read_text())
    sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
    checks={}
    legacy=yaml.safe_load((ROOT/'scenarios/s7_consecutive.yaml').read_text())
    active=yaml.safe_load((ROOT/'scenarios/s7_consecutive_final_restart.yaml').read_text())
    checks['S7_active_restart_definition']=active['pedestrians'][1]['min_ego_speed']==.2 and legacy['pedestrians'][1]['min_ego_speed']==1.
    checks['legacy_S7_unchanged']=sha(ROOT/'scenarios/s7_consecutive.yaml')==runtime['official_S7_sha256']
    checks['native_source_frozen']=sha(ROOT/'src/pp_planning/pp_planning/_lidar_projection.c')==runtime['native_source_sha256']
    checks['decisions_frozen']=sha(ROOT/'scripts/final_experiment_policy.py')==runtime['decisions_sha256']
    checks['entry_band_fixed']=entry_check(6.,5.9)['within_band'] and not entry_check(6.,4.)['within_band']
    checks['no_posthoc_unavoidable_exclusions']=DECISIONS['feasibility']['unavoidable_exclusions']==[]
    checks['stopping_infeasibility_not_collision_claim']=stopping_screen(8.,2.)['collision_unavoidable'] is None
    checks['creep_requested_grid_complete']=len(scenes('creep'))==17 and sum('occluder' not in s for _,s in scenes('creep'))==1
    args=capture.parser().parse_args(['--case','s7','--output','/tmp/not-created-scope-audit','--carla-root','/tmp/no-carla','--plan'])
    _,_,launch,_=capture.commands(args)
    checks['all_selected_followups_in_launch']=all(v in launch for v in (
        'positive_clearance:=true','aeb_path_model:=swept','response_grace_recovery_ticks:=5'))
    checks['legacy_wire_kept']='velocity_unknown' not in (ROOT/'src/pp_msgs/msg/Object.msg').read_text()
    implementations={
      'D_recovery5':'src/pp_planning/pp_planning/response_grace.py',
      'E2_positive_visibility':'src/pp_planning/pp_planning/lidar_visibility.py',
      'B_positive_pedestrian_release':'src/pp_planning/pp_planning/presentation_yield.py',
      'C_bounded_curve_attitude':'src/pp_safety/pp_safety/swept_aeb_trial.py',
      'G_sensor_candidate_and_offset':'src/pp_planning/pp_planning/lidar_occluder_core.py',
      'F_preview_tolerance':'src/pp_planning/pp_planning/occlusion_creep.py',
      'quality_legacy_contract':'src/pp_tracking/pp_tracking/partial_fusion.py',
      'perception_judgment_clock':'src/pp_bridge/pp_bridge/evaluation_capture.py'}
    checks['all_required_modules_exist']=all((ROOT/p).is_file() for p in implementations.values())
    return dict(status='passed' if all(checks.values()) else 'failed',checks=checks,
        local_implementation_registry=implementations,decisions=DECISIONS,
        unresolved_local_decisions=[],requires_CARLA_evidence=[
            'Actual scenario motion/collision/clearance and whole-pipeline timing',
            'Sensor positive-ray coverage on lab scenes and model assumption validation',
            'Observed entry bands and measured stopping/creep speed outcomes'],
        scope='Required final scenarios and original D/E/G/B/C followups. S4/S8-S13/F2-F5 remain explicitly optional in the original README.',
        team_agreement_claimed=False,CARLA_started=False)

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    if a.output.exists():raise ValueError('OUTPUT_EXISTS')
    result=audit_scope();a.output.parent.mkdir(parents=True,exist_ok=True)
    a.output.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    print('FINAL_SCOPE_AUDIT',result['status']);raise SystemExit(0 if result['status']=='passed' else 1)
