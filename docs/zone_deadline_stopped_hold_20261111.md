# 11/11 LiDAR 마감·AEB 정지 응답 수정 재실행

[측정값·CSV·검사 범위](../results/zone_deadline_stopped_hold_20261111/README.md). 최종 커밋의 코드와 결과를 함께 전달한다. 기존 `fe5c7f7` 고정 재생과 달리 아래 명령은 명시적으로 `--working-tree`를 사용해 수정된 실제 파일 해시와 import 경로를 검증·기록한다. 최종 커밋은 `git log -1 --format=%H -- results/zone_deadline_stopped_hold_20261111` 또는 PR #3 결과 코멘트로 확인한다.

실제 launch는 `src/pp_bringup/launch/presentation_trial.launch.py`다. `integration_recovery:=true`는 `response_grace:=true`를 요구하며 `pp_tracking.partial_fusion`과 `pp_safety.partial_aeb_trial`을 선택한다. `occluder_source:=lidar`는 `pp_planning.lidar_zone_trial`과 `lidar_sparse_recovery=true`를 선택한다. 이번 변경은 이 노드 파일에 적용되어 기존 launch 옵션으로 활성화된다. 새 발행 budget 기본값은 25 ms다.

## Ubuntu 22.04 / ROS2 Humble

기존 프로젝트와 공유 자료를 덮어쓰지 않는 새 clone·새 출력 폴더에서 실행한다. 작업 폴더는 `$HOME/pp_deadline_replay/troy`다. 이후 결과가 더 올라왔다면 `REPLAY_COMMIT`을 이번 전달 코멘트의 전체 SHA로 고정한다.

```bash
mkdir -p "$HOME/pp_deadline_replay"
git clone -b feat/yongjae-prototype-checkpoint https://github.com/yjl78963/programming-project-troy.git "$HOME/pp_deadline_replay/troy"
cd "$HOME/pp_deadline_replay/troy"
REPLAY_COMMIT=$(git log -1 --format=%H -- results/zone_deadline_stopped_hold_20261111)
git checkout --detach "$REPLAY_COMMIT"
python3 scripts/materialize_replay_context.py "$PWD"
source /opt/ros/humble/setup.bash
sudo apt-get update
sudo apt-get install -y python3-colcon-common-extensions python3-venv \
  ros-humble-rosidl-default-generators ros-humble-nav-msgs ros-humble-sensor-msgs \
  ros-humble-diagnostic-msgs ros-humble-tf2-ros ros-humble-rosgraph-msgs
colcon build --symlink-install --packages-select pp_msgs pp_tracking pp_planning pp_safety pp_bridge pp_detection pp_bringup pp_integration
python3 -m venv --system-site-packages "$HOME/pp_deadline_replay/venv"
"$HOME/pp_deadline_replay/venv/bin/python" -m pip install numpy==1.26.4 mcap==1.3.1 lz4==4.4.5 zstandard==0.25.0
export P0_PYTHON="$HOME/pp_deadline_replay/venv/bin/python"

# 원본 약 9.3 GB + 추출 약 9.3 GB + 임시 index 수 GB의 공간을 확인한다.
df -h /workspace "$HOME/pp_deadline_replay"
md5sum /workspace/drive_data/pp_runs/integ/share_20261111_fe5.tar
# 85c9409eca00a6f5864940bdd63196cb와 일치하는지 확인
tar -tf /workspace/drive_data/pp_runs/integ/share_20261111_fe5.tar
mkdir "$HOME/pp_deadline_replay/raw"
tar -xf /workspace/drive_data/pp_runs/integ/share_20261111_fe5.tar -C "$HOME/pp_deadline_replay/raw"
RECORDED_REPLAY_DOMAIN_ID=98 bash scripts/run_full_sensor_replay.sh \
  --bag "$HOME/pp_deadline_replay/raw/closed_s3_prop_fe5_det" --mode lidar \
  --working-tree --zone-deadline --output-root "$HOME/pp_deadline_replay/s3_results"
RECORDED_REPLAY_DOMAIN_ID=98 bash scripts/run_full_sensor_replay.sh \
  --bag "$HOME/pp_deadline_replay/raw/closed_s2_d14_aeb_fe5_det" --mode aeb \
  --working-tree --stopped-hold-audit --output-root "$HOME/pp_deadline_replay/aeb_results"
```

각 output-root는 아직 없는 경로로 지정한다. `FULL_SENSOR_RESULT passed`, `ticks.csv`, `summary.json`을 확인한다. 기준 실패는 exit 1, 입력·환경 부족은 exit 2다. 원본 tar/MCAP은 읽기만 하며 정상 종료 후 임시 SQLite index는 삭제된다. 같은 ROS domain의 다른 실행을 중단하고 실행한다.

## 이전 bag 회귀 검사

이전 archive를 별도 빈 폴더에 추출한 뒤 실행한다. S3는 s=61 m까지의 전체 측면 통과를 검사한다. AEB는 전체 bag을 입력하고 4410–4424를 지정해 비교한다.

```bash
mkdir "$HOME/pp_deadline_replay/old_raw"
tar -xf /workspace/drive_data/pp_runs/integ/share_20261111_replay.tar -C "$HOME/pp_deadline_replay/old_raw"
RECORDED_REPLAY_DOMAIN_ID=98 bash scripts/run_full_sensor_replay.sh \
  --bag "$HOME/pp_deadline_replay/old_raw/closed_s3_prop_replay_det" --mode lidar \
  --working-tree --zone-deadline --output-root "$HOME/pp_deadline_replay/old_s3_results"
RECORDED_REPLAY_DOMAIN_ID=98 bash scripts/run_full_sensor_replay.sh \
  --bag "$HOME/pp_deadline_replay/old_raw/closed_s2_d14_aeb_replay_det" --mode aeb \
  --working-tree --stopped-hold-audit --through-tick 4424 \
  --output-root "$HOME/pp_deadline_replay/old_aeb_results"
```

## 검사와 CARLA 전달

`scripts/run_brake_and_ego_mask_checks.sh`, `scripts/run_integration_recovery_checks.sh`는 기존 관련 코어·ROS 검사를 실행한다. `scripts/check_zone_deadline_ros.py --output /새/경로/summary.json`은 ROS 환경·프로젝트 install을 source하고 planning/tracking/safety/integration의 src를 PYTHONPATH에 넣어 실행한다. [실제 실행 명령](../results/zone_deadline_stopped_hold_20261111/commands.json)과 `checks/` 로그가 환경별 근거다.

연구실의 기존 combined workspace에는 같은 최종 40자리 SHA를 `scripts/install_presentation_trials.sh` 또는 `scripts/install_integration_p0_trials.sh`에 지정하는 기존 절차를 사용한다. 새 vector XYZ helper도 설치 목록에 포함했다. 설치기는 기준 소스를 확인하고 기존 파일을 backup한다. control 제공자 및 fusion ground/feet 문맥은 기존 c322bd0 절차를 유지한다.

CARLA에서는 control `c322bd0`와 **이번 최종 커밋**을 사용하고 `p0_trial:=true response_grace:=true integration_recovery:=true`, S3 proposed의 `occlusion_creep:=true occluder_source:=lidar`, 기존 0.1배속 락스텝 조건으로 김재원이 재시험한다. 이 문서의 ROS 입력 재생은 그 전체 launch, GPU/DDS 부하, risk 마감, 실제 크리프 진행·latch·접촉을 검증하지 않는다. 실제 bag에서는 안전 TTC 3틱이 없어 AEB hold 해제 이벤트가 없었으며, 해제 자체는 ROS 합성 회귀로 확인했다.

11/10 audit의 원래 273054–273070은 LiDAR·정적 TF 미녹화로 계속 판정 불가다. 새 실행 결과로 원래 판정을 바꾸지 않는다.
