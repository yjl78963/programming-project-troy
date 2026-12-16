# 11/12 이전 Fusion·AEB·LiDAR 수정과 실제 녹화 재처리

후속 도구는 [원본 확보·새 녹화 절차](aeb_audit_original_request_20261112.md)를 따른다. 같은 실행의 `--sensor-bag` 연결, 근거를 검증한 `--sensor-evidence` 정적 문맥, 새 녹화의 `--capture-manifest`·가시 구간·정지까지 제동 검사를 추가했다. [후속 결과](../results/aeb_audit_followup_20261112/README.md)는 기존 결과와 별도로 보존한다.

이 문서와 `results/recorded_replay_20261112/`를 포함하는 커밋이 전달할 실행 버전이다. 커밋 번호는 `git log -1 --format=%H -- results/recorded_replay_20261112`로 확인한다. 커밋 자체의 SHA를 그 커밋 내용에 넣을 수 없으므로, 결과는 실행 소스 SHA-256과 이 경로의 Git 이력으로 연결한다. 원격 push와 발표 결과 반영은 하지 않았다.

## 기준과 실행 경로

- 복원 기준 HEAD: `919e12101f5bfe1c97fffd6250c591e8317c5053`. 인수인계의 미커밋 수정과 신규 파일을 보존한 별도 브랜치에서 작업했다.
- 비교 control: `c322bd0b8e2c7f63d6dfd0a8f10bc9d1902b1c54`, 기존 trial: `490797adc00d41da5b64b7ca03b48ee6fe35d556`.
- 실제 통합 launch: `src/pp_bringup/launch/presentation_trial.launch.py`가 해시를 확인한 control의 `integ.launch.py`에 위임한다. `p0_trial:=true response_grace:=true integration_recovery:=true`에서 Fusion은 `pp_tracking.partial_fusion`, AEB는 `pp_safety.partial_aeb_trial`이다. `occluder_source:=lidar`이면 `pp_planning.lidar_zone_trial`과 `lidar_sparse_recovery=true`를 선택한다. proposed 시험에는 `occlusion_creep:=true`도 사용한다.
- 복원 브랜치에 원래 없는 control 제공자 11개는 검증용 독립 clone에만 c322bd0에서 복사했다. `scripts/materialize_replay_context.py`가 같은 절차를 수행하며 다른 내용의 기존 파일을 덮어쓰지 않는다.

## 수정의 의미

원본 `share_20261111_rec.tar/closed_s2_d14_aeb_rec.csv`와 `rec_diag_20261111.txt`에서 1008255–1008257 미확정 정지, 1008258–1008260 TTC 제동(0.343582→0.313357 s), 1008261의 `PUBLISHED_PARTIAL_OBJECTS`/객체 수 0/`RECEIVED_EMPTY`/목표 8.33 m/s를 확인했다. 같은 archive의 launch 로그는 1008267 충돌을 기록하고, CSV 속도는 4.935 m/s다. 발췌와 원본 member 해시는 결과의 `original_evidence/`에 있으며 새 노드 출력과 구분한다.

Fusion의 기존 Object 메시지에는 `position_unconfirmed` 필드가 없다. 위치 미확인 박스를 직전 위치와 유일하게 연결하지 못하면 해당 틱 전체의 ObjectArray를 보류한다. 진단은 `UNLOCALIZED_DETECTIONS_WITHHELD`이다. 추적 상태와 확인된 위치는 보존하되 새 측정으로 갱신하지 않는다. 연결 가능한 보류 객체와 속도 미확정 객체는 기존 wire의 confidence/support=0으로 불확실성을 표시하여 AEB가 `AEB_UNCONFIRMED_OBJECT_STOP`을 내도록 한다.

첫 실제 재생에서는 위치 미확인 뒤의 짧은 detector gap인 1008268·1008270이 빈 목록으로 나왔다. 기존 tracker의 `max_gap_ticks=2` 동안 `UNLOCALIZED_DETECTION_GAP_WITHHELD`로 보류하도록 보완했다. 이 시간은 유효한 새 검출 없이 무한히 연장되지 않으며, rewind 때 초기화된다. 최초 실패 CSV도 결과에 남긴다.

AEB는 TTC 제동 후 **원래 측정 속도의 절댓값 <0.1 m/s**, 또는 **현재 유효·완전한 TTC > 기존 1.5 s 기준이 3틱 연속**일 때 해제한다. 빈 목록, 위치/속도 미확정, 누락, TTC 없음/무한대, 중복 틱은 안전 연속 판정에 넣지 않는다. 음속 정규화 전 속도를 사용하므로 -0.15 m/s를 정지로 오인하지 않으며 -0.052 m/s는 속도 조건을 충족한다. 기준 노드가 내는 요청은 잠시 보관하고 최종 판단을 틱당 한 번만 발행한다.

LiDAR는 `lidar_top → base_link` 변환 직후 **-2.6≤x≤2.6 AND |y|≤1.2**인 점을 z와 관계없이 제외하고 map 변환·클러스터링을 진행한다. 제거 점수와 필터 프레임은 `/planning/occluder_status`에 기록한다.

마스크만 적용한 실제 재생에서는 두 추가 원인이 확인됐다. S2 1011230에 낮은 점 2개가 2 m 연결로 차량 후보를 59 m까지 늘렸고, 이후 낮은 횡단 구조물이 차량의 lateral gap과 정지 판정을 오염시켰다. recovery의 2 m 연결은 높이 1.5 m 이상인 차량 구조 지지점으로 구성하고, 낮은 표면은 경로·횡방향 각각 0.5 m 이내에서만 편입한다. 1.5 m는 기존 바닥 0.3 m + 요구 높이 1.2 m와 같다. 이는 차량 가림 후보의 클러스터 조건이며 보행자 Fusion 점군/검출을 삭제하지 않는다. S3에서는 앞쪽 ROI에서 바깥 표면이 사라져 가시 폭의 중점이 움직였다. recovery 정지 판정은 통행 경로에 가까운 측면을 추적하여 이 현상과 실제 측면 이동을 구분한다. 기존 0.3 m 이동 임계값은 유지한다. 지도 장애물 위치나 특정 후보 ID를 입력하지 않는다.

## 실제 재생의 범위와 한계

Ubuntu 22.04.5 / ROS2 Humble / Python 3.10.12 컨테이너에서 MCAP의 실제 CDR을 ROS publisher로 전달하고 수정 노드의 새 publisher 출력을 수집했다. 입력 헤더로 동기화하므로 원래 DDS 도착 지연을 재현하지 않는다. 기록된 ego 궤적은 고정되어 있다. 새 제어의 충돌 회피·정지 위치·재출발 성공을 증명하는 CARLA 폐루프 시험은 아니다.

주 bag에 빠진 정적 문맥은 `/workspace/drive_data/pp_bags/20261105_handoff/20261105_S2_d25m_vp2_seed1`의 실제 route/zones/CameraInfo를 명시적으로 사용했다. 매 ego 틱의 route_s 일치와 주 bag의 정적 TF 기하 일치를 확인하며 다른 점군이나 객체로 대체하지 않는다. `/clock`은 명시 옵션 `--clock-from-ego`로 기록된 ego stamp에서 만든다. 정적 문맥의 header만 현재 기록 stamp에 맞춘다. 따라서 통과는 이 보조 문맥을 사용한 조건부 결과다.

최신 AEB에는 RGB와 CameraInfo가 없다. 재생 전용 `RecordedDetectionFusion`은 RGB 픽셀 검사 대신 검증된 실제 CameraInfo를 사용한다. Fusion의 위치 계산·추적·발행 코드는 동일하다. 이미지 픽셀이나 검출은 만들지 않았다. 운영 CARLA Fusion의 RGB gate는 변경하지 않았다.

11/10 AEB audit에는 detections/ego/zone_info만 있고 같은 녹화의 LiDAR와 정적 TF가 없다. `/perception/detections`와 `/ego/state`만으로 현재 Fusion의 위치를 다시 계산할 수 없어 **판정 불가**다. 다른 실행의 LiDAR로 채우지 않았다. CSV 511행은 입력 조사이며 `not_run_missing_recorded_inputs`로 구분한다. 해당 기록을 성공으로 세지 않는다.

모든 CSV의 `objects_state=not_emitted`와 개수 공란은 발행 보류, `empty`와 개수 0은 실제 빈 메시지다. LiDAR 전용 재생의 objects는 `not_applicable`이다. 후보 ID와 모든 후보를 함께 기록하므로 요약 후보 하나만으로 다른 후보를 숨기지 않는다. 스쿨존 초과 틱 수는 기록된 ego 속도에서 측정한다.

후보 ID는 각 재생에서 새로 부여되므로 원본 ID와 숫자가 같을 필요는 없다. 최초 정지 확정 후보를 s 구간으로 식별한 뒤, 간격이 기준 밖인 초기 확정을 건너뛰지 않고 해당 ID의 정지 확정·s 구간·간격을 끝까지 독립적으로 재검사했다.

## Ubuntu 22.04에서 같은 버전 재실행

ROS2 Humble 설치 상태에서 아래를 실행한다. `troy-recorded-replay.bundle`은 이 작업에서 만든 로컬 전달용 bundle이다. 원본 공유 자료 경로는 바꾸지 않는다. 기존 저장소를 덮어쓰지 않는 새 clone을 사용한다.

```bash
mkdir -p "$HOME/pp_replay"
git clone -b fix/recorded-replay-20261112 /전달받은/경로/troy-recorded-replay.bundle "$HOME/pp_replay/troy"
cd "$HOME/pp_replay/troy"
git log -1 --format='%H %s'
python3 scripts/materialize_replay_context.py "$PWD"
source /opt/ros/humble/setup.bash
# ROS와 build 의존성 설치가 필요한 Ubuntu 호스트에서 한 번 실행
sudo apt-get update
sudo apt-get install -y python3-colcon-common-extensions python3-venv \
  ros-humble-rosidl-default-generators ros-humble-nav-msgs ros-humble-sensor-msgs \
  ros-humble-diagnostic-msgs ros-humble-tf2-ros ros-humble-rosgraph-msgs
colcon build --symlink-install --packages-select pp_msgs pp_tracking pp_planning pp_safety pp_bridge pp_detection pp_bringup pp_integration
source install/setup.bash
python3 -m venv --system-site-packages "$HOME/pp_replay/venv"
"$HOME/pp_replay/venv/bin/python" -m pip install numpy==1.26.4 mcap==1.3.1 lz4==4.4.5 zstandard==0.25.0
export P0_PYTHON="$HOME/pp_replay/venv/bin/python"
REPLAY_TAG=$(date -u +%Y%m%dT%H%M%SZ)
bash scripts/run_shared_recordings.sh \
  --drive-root /workspace/drive_data \
  --scratch-root "$HOME/pp_replay/${REPLAY_TAG}_inputs" \
  --output-root "$HOME/pp_replay/${REPLAY_TAG}_results"
```

실행 폴더는 `$HOME/pp_replay/troy`다. 입력 추출 도구는 새 scratch 폴더에 요청한 MCAP/YAML만 만들고 원본 archive는 읽기만 한다. 확인할 출력은 각 case의 `ticks.csv`, `summary.json`, 전체 `runs.json`과 `input_manifest.json`이다. `REPLAY_RESULT=... passed/failed/inconclusive`가 출력된다. 현 공유 자료로는 audit의 판정 불가 때문에 전체 종료 코드 2가 정상적으로 예상된다. 기준 실패는 1, 모두 통과해야 0이다.

audit의 누락은 Ubuntu에서도 해결되지 않는다. 같은 실행의 실제 입력을 확보하거나 기준 A14m를 다음 토픽과 함께 다시 녹화해야 한다. 서로 다른 실행의 점군·ego를 섞으면 안 된다.

```bash
# 실행 중인 동일 CARLA 세션의 별도 터미널: 새 출력 경로 지정
source /opt/ros/humble/setup.bash
source "$HOME/pp_replay/troy/install/setup.bash"
ros2 bag record -s mcap -o "$HOME/pp_replay/A14_complete_new" \
  /clock /tf /tf_static /map/route /map/zones /ego/state /ego/lidar/points \
  /ego/camera/front/camera_info /perception/detections /planning/zone_info

cd "$HOME/pp_replay/troy"
P0_PYTHON="$HOME/pp_replay/venv/bin/python" bash scripts/run_recorded_release.sh \
  --bag "$HOME/pp_replay/A14_complete_new" --mode aeb --scenario S2_14m \
  --source-label A14_complete_new --clock-from-ego \
  --output-root "$HOME/pp_replay/A14_complete_new_results"
```

이 명령은 녹화가 완전할 때 전체 bag의 제동 유지와 빈 출력 수를 확인한다. 새 녹화의 아이 노출 구간 틱을 확인한 다음 `--start-tick N --end-tick M`을 추가해 요청한 기준 구간을 한정한다. 원래 273054–273070 검증에는 **원래 실행과 일치하는 누락 입력**이 필요하다. MCAP storage plugin이 없다면 `sudo apt-get install ros-humble-rosbag2-storage-mcap`이 녹화에 추가로 필요하다. 본 재처리 도구 자체는 Python MCAP reader를 사용한다.

팀원의 S3, S2 4.5/14 m proposed·LiDAR, 기준 A 4.5/8/14 m, R1/R2 CARLA 재시험이 다음 단계다. B 항목 `TRACK_NOT_REOBSERVED` 이후 재출발 정책은 이번에 바꾸지 않았다. 발표 반영은 그 재시험 통과 뒤 결정한다.
