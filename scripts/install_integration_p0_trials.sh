#!/usr/bin/env bash
# Install only additive trial/audit files from a pinned local git object.
set -e
trial_revision=${1:?검증된 40자리 커밋 SHA를 지정하세요}
trial_python="${P0_PYTHON:-$HOME/pp_venvs/detector_cpu/bin/python}"
"$trial_python" - "$trial_revision" <<'INSTALL_P0'
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile

revision=sys.argv[1]
if not re.fullmatch('[0-9a-f]{40}',revision):raise SystemExit('40자리 커밋 SHA가 필요합니다.')
repo=Path(subprocess.check_output(['git','rev-parse','--show-toplevel'],text=True).strip())
os.chdir(repo)
def read_at(path):return subprocess.check_output(['git','show',revision+':'+path])
manifest=json.loads(read_at('scripts/integration_p0_baseline.json'))
bad=[];source_hashes={};reviewed_variants=[]
for path,expected in manifest['required_source_sha256'].items():
    p=repo/path
    if p.is_symlink():
        bad.append('SYMLINK: '+path);continue
    if not p.is_file():
        bad.append('MISSING_OR_NOT_FILE: '+path);continue
    actual=hashlib.sha256(p.read_bytes()).hexdigest()
    allowed={expected,*manifest.get('reviewed_comment_only_sha256',{}).get(path,[])}
    if actual not in allowed:bad.append('CONTENT_CHANGED: '+path)
    else:
        source_hashes[path]=actual
        if actual!=expected:reviewed_variants.append(path)
if bad:raise SystemExit('기준 소스를 확인해야 합니다. 덮어쓰지 않고 중단합니다:\n'+'\n'.join(bad))
paths=[
 'src/pp_planning/pp_planning/supervisor_startup_trial.py',
 'src/pp_planning/pp_planning/risk_speed_trial.py',
 'scripts/check_integration_p0_ros.py','scripts/run_integration_p0_trial.sh',
 'scripts/audit_fusion_clock_qos.py','scripts/run_day45_saved_audit.sh',
 'scripts/integration_p0_baseline.json',
 'docs/plans/2026-11-08-execution.md',
 'docs/proposals/2026-11-08-startup-and-ego-speed.md',
 'docs/proposals/2026-11-08-yield-and-object-fusion.md',
 'docs/drafts/2026-11-08-integration-reply.md',
 'docs/results/integration_p0_ros_2026-11-08.json',
 'docs/results/integration_p0_source_compatibility_2026-11-08.json',
 'src/pp_planning/pp_planning/risk_context_trial.py',
 'src/pp_planning/pp_planning/_integration_reference/__init__.py',
 'src/pp_planning/pp_planning/_integration_reference/context.py',
 'src/pp_planning/pp_planning/_integration_reference/risk_ctx.py',
 'src/pp_planning/pp_planning/_integration_reference/reference.json',
 'scripts/check_p0_context_ros.py','scripts/run_p0_context_trial.sh',
 'docs/p0_context_trial_notes.md',
 'docs/results/day45_fusion_clock_qos_audit_user_report.json',
 'docs/results/day46_p0_context_cloud_verified.json',
 'src/pp_bringup/launch/p0_core_trial.launch.py',
 'scripts/prepare_p0_launch.py','scripts/run_p0_launch_preflight.sh',
 'docs/p0_launch_preflight_notes.md',
 'docs/results/day46_p0_context_user_report.json',
 'docs/results/day47_p0_launch_cloud_verified.json',
 'scripts/check_c3_cpu_sample.py','scripts/run_c3_cpu_sample.sh',
 'docs/c3_cpu_sample_notes.md',
 'docs/results/day47_p0_launch_user_report.json',
 'docs/results/day48_c3_cpu_sample_cloud_verified.json',
 'scripts/build_c3_detection_cache.py','scripts/run_c3_detection_cache.sh',
 'docs/c3_detection_cache_notes.md',
 'docs/results/day48_c3_cpu_sample_user_report.json',
 'docs/results/day49_c3_detection_cache_cloud_verified.json',
 'scripts/build_c3_replay_bag.py','scripts/run_c3_replay_bag.sh',
 'docs/c3_replay_bag_notes.md','docs/plans/2026-11-09-priority.md',
 'docs/results/day49_c3_detection_cache_user_report.json',
 'docs/results/day50_c3_replay_bag_cloud_verified.json',
 'src/pp_safety/pp_safety/aeb_speed_trial.py',
 'src/pp_bringup/launch/p0_aeb_trial.launch.py',
 'scripts/check_p0_aeb_ros.py','scripts/run_p0_aeb_trial.sh','scripts/p0_aeb_baseline.json',
 'docs/p0_aeb_trial_notes.md','docs/results/day50_c3_replay_bag_user_report.json',
 'docs/results/day51_presentation_fixes_cloud_verified.json',
 'src/pp_planning/pp_planning/presentation_yield.py','src/pp_planning/pp_planning/presentation_risk.py',
 'src/pp_tracking/pp_tracking/presentation_range.py','src/pp_tracking/pp_tracking/presentation_fusion.py',
 'src/pp_bringup/launch/presentation_trial.launch.py',
 'src/pp_planning/test/test_presentation_yield.py','src/pp_tracking/test/test_presentation_range.py',
 'scripts/check_presentation_ros.py','scripts/run_presentation_checks.sh','scripts/run_presentation_trial.sh',
 'scripts/presentation_baseline.json','scripts/install_presentation_trials.sh',
 'docs/presentation_fixes_handoff.md','docs/drafts/2026-11-09-presentation-reply.md',
 'scripts/check_research_priority.py','scripts/run_research_priority_checks.sh',
 'docs/research_priority_runbook.md','docs/results/research_priority_cloud_verified_2026-11-09.json',
 'docs/results/day51_p0_aeb_user_report.json',
 'src/pp_bringup/config/aeb_straight_trial.yaml','scripts/check_aeb_yaw_profile_ros.py',
 'docs/aeb_yaw_trial_notes.md',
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
contents={path:read_at(path) for path in paths}
notes=Path(os.environ.get('P0_BACKUP_ROOT',str(Path.home()/'pp_notes/integration_p0')));notes.mkdir(parents=True,exist_ok=True)
backup=Path(tempfile.mkdtemp(prefix='install_backup_',dir=notes))
for path,data in contents.items():
    dest=repo/path
    if dest.is_symlink():raise SystemExit('심볼릭 링크 경로는 설치하지 않습니다: '+path)
for path,data in contents.items():
    dest=repo/path;dest.parent.mkdir(parents=True,exist_ok=True)
    if dest.exists() and dest.read_bytes()!=data:
        saved=backup/path;saved.parent.mkdir(parents=True,exist_ok=True);saved.write_bytes(dest.read_bytes())
    if not dest.exists() or dest.read_bytes()!=data:
        with tempfile.NamedTemporaryFile(dir=dest.parent,delete=False) as f:f.write(data);temporary=f.name
        os.replace(temporary,dest)
(backup/'installation.json').write_text(json.dumps({'revision':revision,'source_sha256':source_hashes,'reviewed_comment_only_sources':reviewed_variants,'files':{p:hashlib.sha256(d).hexdigest() for p,d in contents.items()}},indent=2)+'\n')
for path in reviewed_variants:print('P0_REVIEWED_COMMENT_ONLY_SOURCE='+path)
print('BACKUP_DIR='+str(backup)+'\nP0_TRIAL_FILES_READY')
INSTALL_P0
