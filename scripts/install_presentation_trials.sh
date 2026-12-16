#!/usr/bin/env bash
# Additive research-PC installer. Run in the already built combined workspace.
set -e
trial_revision=${1:?40자리 검증 커밋 SHA 필요}
trial_python="${PRESENTATION_PYTHON:-/usr/bin/python3}"
"$trial_python" - "$trial_revision" <<'INSTALL_PRESENTATION'
import hashlib,json,os,re,subprocess,sys,tempfile
from pathlib import Path
revision=sys.argv[1]
if not re.fullmatch('[0-9a-f]{40}',revision):raise SystemExit('40자리 검증 커밋 SHA 필요')
repo=Path(subprocess.check_output(['git','rev-parse','--show-toplevel'],text=True).strip())
os.chdir(repo)
read=lambda path:subprocess.check_output(['git','show',revision+':'+path])
manifest=json.loads(read('scripts/presentation_baseline.json'))
bad=[];source={}
for name,digest in manifest['required_source_sha256'].items():
 p=repo/name
 if p.is_symlink() or not p.is_file():bad.append('MISSING_OR_SYMLINK:'+name)
 else:
  actual=hashlib.sha256(p.read_bytes()).hexdigest()
  if actual not in {digest,*manifest.get('reviewed_comment_only_sha256',{}).get(name,[])}:bad.append('SOURCE_CHANGED:'+name)
  else:source[name]=actual
if bad:raise SystemExit('원본은 덮어쓰지 않습니다. 연구실 통합 소스 확인 필요:\n'+'\n'.join(bad))
paths=[
 'src/pp_safety/pp_safety/aeb_speed_trial.py',
 'src/pp_planning/pp_planning/presentation_yield.py','src/pp_planning/pp_planning/presentation_risk.py',
 'src/pp_planning/pp_planning/risk_speed_trial.py','src/pp_planning/pp_planning/supervisor_startup_trial.py',
 'src/pp_tracking/pp_tracking/presentation_range.py','src/pp_tracking/pp_tracking/presentation_fusion.py',
 'src/pp_bringup/launch/presentation_trial.launch.py',
 'src/pp_planning/test/test_presentation_yield.py','src/pp_tracking/test/test_presentation_range.py',
 'scripts/check_presentation_ros.py','scripts/run_presentation_checks.sh','scripts/run_presentation_trial.sh',
 'scripts/presentation_baseline.json','docs/presentation_fixes_handoff.md',
 'scripts/check_p0_aeb_ros.py','scripts/p0_aeb_baseline.json',
 'scripts/check_research_priority.py','scripts/run_research_priority_checks.sh',
 'docs/research_priority_runbook.md','docs/results/day51_p0_aeb_user_report.json',
 'src/pp_bringup/config/aeb_straight_trial.yaml','scripts/check_aeb_yaw_profile_ros.py',
 'docs/aeb_yaw_trial_notes.md','src/pp_bringup/launch/p0_aeb_trial.launch.py',
 'src/pp_planning/pp_planning/response_grace.py','src/pp_planning/pp_planning/supervisor_response_grace.py',
 'src/pp_planning/test/test_response_grace.py','scripts/check_supervisor_response_grace.py',
 'scripts/run_supervisor_response_grace_checks.sh','docs/supervisor_response_grace_notes.md',
 'src/pp_planning/pp_planning/occlusion_creep.py','src/pp_planning/pp_planning/presentation_creep_risk.py',
 'src/pp_planning/pp_planning/lidar_occluder_core.py','src/pp_planning/pp_planning/lidar_zone_trial.py',
 'src/pp_planning/test/test_occlusion_creep.py','src/pp_planning/test/test_lidar_occluders.py',
 'scripts/check_occlusion_trials_ros.py','scripts/run_occlusion_trials_checks.sh',
 'src/pp_safety/pp_safety/aeb_attitude_audit.py','scripts/audit_aeb_attitude.py',
 'scripts/run_aeb_attitude_audit.sh','docs/occlusion_trials.md',
 'scripts/export_aeb_audit_input.py','scripts/run_aeb_input_export.sh',
 'src/pp_safety/pp_safety/partial_aeb_trial.py',
 'src/pp_tracking/pp_tracking/partial_position_core.py','src/pp_tracking/pp_tracking/partial_fusion.py',
 'src/pp_planning/test/test_lidar_recovery.py','src/pp_tracking/test/test_partial_position.py',
 'scripts/check_integration_recovery_ros.py','scripts/run_integration_recovery_checks.sh',
 'src/pp_safety/pp_safety/aeb_brake_hold.py','src/pp_safety/test/test_aeb_brake_hold.py',
 'src/pp_planning/test/test_ego_mask.py','scripts/check_brake_and_ego_mask_ros.py',
 'scripts/run_brake_and_ego_mask_checks.sh','scripts/replay_recorded_recovery.py','scripts/run_recorded_recovery_replay.sh',
 'scripts/replay_recorded_release.py','scripts/run_recorded_release.sh',
 'scripts/replay_full_sensor_bag.py','scripts/run_full_sensor_replay.sh','scripts/check_full_sensor_criteria.py',
 'scripts/check_zone_deadline_ros.py','src/pp_tracking/pp_tracking/fusion_ros_adapter.py',
 'src/pp_tracking/pp_tracking/recorded_fusion.py',
 'scripts/materialize_replay_context.py','scripts/replay_shared_recordings.py','scripts/run_shared_recordings.sh',
 'scripts/replay_sensor_inputs.py','scripts/check_replay_sensor_inputs.py',
 'scripts/prepare_aeb14_workspace.py','scripts/record_aeb14_retest.py']
contents={name:read(name) for name in paths}
for name in contents:
 if (repo/name).is_symlink():raise SystemExit('설치 대상 심볼릭 링크:'+name)
notes=Path(os.environ.get('PRESENTATION_BACKUP_ROOT',str(Path.home()/'pp_notes/presentation_fixes')))
notes.mkdir(parents=True,exist_ok=True);backup=Path(tempfile.mkdtemp(prefix='install_backup_',dir=notes))
for name,data in contents.items():
 target=repo/name;target.parent.mkdir(parents=True,exist_ok=True)
 if target.exists() and target.read_bytes()!=data:
  saved=backup/name;saved.parent.mkdir(parents=True,exist_ok=True);saved.write_bytes(target.read_bytes())
 if not target.exists() or target.read_bytes()!=data:
  with tempfile.NamedTemporaryFile(dir=target.parent,delete=False) as f:f.write(data);temporary=f.name
  os.replace(temporary,target)
(backup/'installation.json').write_text(json.dumps(dict(revision=revision,source_sha256=source,
 files={p:hashlib.sha256(b).hexdigest() for p,b in contents.items()}),indent=2)+'\n')
print('BACKUP_DIR='+str(backup)+'\nPRESENTATION_FILES_READY')
INSTALL_PRESENTATION
