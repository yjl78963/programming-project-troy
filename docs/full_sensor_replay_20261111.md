# 11/11 새 full-sensor bag 재생

[측정값·틱 CSV·근거](../results/full_sensor_replay_20261111/README.md). 판단 노드는 `fe5c7f71044b6075a42b0c3632b164a4b0fbe182`, 이전 재생 도구 기준은 `8d7d3d013789f1dba66f20b7068e1778f66d9ebf`다. 변경 범위는 입력 연결, 진단 수집, 판정·결과 기록, 설치 목록뿐이다. `src/`의 판단 코드는 변경하지 않았다.

## 실제 수행 범위

Ubuntu 22.04 / ROS2 Humble / Python 3.10에서 독립 clone을 빌드하고 ROS publisher → 실제 노드 → 새 publisher 출력을 검사했다. S3는 `LidarZoneInfoManager(lidar_sparse_recovery=true)`, AEB는 RGB gate를 포함한 `PartialObservationFusion` → `PartialObservationAeb`다. `RecordedDetectionFusion`은 사용하지 않았다.

두 bag은 각각 자기 실행의 clock, TF, 센서만 사용한다. S3는 `/map/route`, `/map/zones`를, AEB는 같은 bag의 `/planning/zone_info`를 구역·제한속도 문맥으로 사용한다. 기록된 objects, AEB 요청·진단, control 출력은 입력으로 사용하지 않는다. AEB의 map 제공 노드를 새로 실행한 검사는 아니므로 기록된 `zone_info` 문맥에 대한 검사다. 정적 TF·CameraInfo·clock을 다른 실행에서 빌리거나 생성하지 않았다.

CDR을 역직렬화해 원래 메시지 값을 발행하되 ego 헤더 시각에 맞춰 필요한 센서를 먼저 전달한다. 노드의 읽기 가능한 캐시와 TF 준비를 기다린 후 ego를 전달하고, 동일 tick/stamp의 진단·출력을 수집한다. 입력 캐시나 판단 상태를 직접 변경하지 않는다. 모든 선택 토픽의 기록 수와 발행 수가 같으며 매 틱 입력 준비를 확인한다. 이는 헤더 동기 재생이고 원래 DDS 도착 지연 재현은 아니다. 원래 CARLA ego 궤적은 고정되어 있어 새 판단으로 충돌·정지 위치·재출발이 달라질지는 이 검사로 증명할 수 없다.

녹화는 팀원 보고 control `c322bd0` / 설치 trial `490797a`, `integration_recovery` 끔이다. archive 버전 파일 첫 줄의 통합 workspace HEAD는 별도로 `869fd2f`다. 재생은 `fe5c7f7`의 recovery 노드를 직접 선택한다. 기록과 재생의 버전·옵션을 혼동하지 않는다. `p0_trial/response_grace/integration_recovery=true`는 해당 노드 선택에 대응하는 표기이며 전체 launch·Supervisor를 실행한 결과는 아니다.

## Ubuntu 22.04 재실행

실행 폴더는 아래 `$HOME/pp_new_replay/troy`다. 원본 자료는 `/workspace/drive_data`에 그대로 둔다. ROS2 Humble이 설치된 호스트에서 새 clone을 사용한다. 결과 경로의 최신 커밋으로 고정하고 PR 코멘트의 최종 SHA와 비교한다.

```bash
mkdir -p "$HOME/pp_new_replay"
git clone -b feat/yongjae-prototype-checkpoint https://github.com/yjl78963/programming-project-troy.git "$HOME/pp_new_replay/troy"
cd "$HOME/pp_new_replay/troy"
REPLAY_COMMIT=$(git log -1 --format=%H -- results/full_sensor_replay_20261111)
git checkout --detach "$REPLAY_COMMIT"
python3 scripts/materialize_replay_context.py "$PWD"
source /opt/ros/humble/setup.bash
sudo apt-get update
sudo apt-get install -y python3-colcon-common-extensions python3-venv \
  ros-humble-rosidl-default-generators ros-humble-nav-msgs ros-humble-sensor-msgs \
  ros-humble-diagnostic-msgs ros-humble-tf2-ros ros-humble-rosgraph-msgs
colcon build --symlink-install --packages-select pp_msgs pp_tracking pp_planning pp_safety pp_bridge pp_detection pp_bringup pp_integration
python3 -m venv --system-site-packages "$HOME/pp_new_replay/venv"
"$HOME/pp_new_replay/venv/bin/python" -m pip install numpy==1.26.4 mcap==1.3.1 lz4==4.4.5 zstandard==0.25.0
export P0_PYTHON="$HOME/pp_new_replay/venv/bin/python"
python3 scripts/check_full_sensor_criteria.py -v

# 새 빈 폴더에만 추출; archive와 기존 추출본은 보존
mkdir "$HOME/pp_new_replay/raw"
tar -xf /workspace/drive_data/pp_runs/integ/share_20261111_replay.tar -C "$HOME/pp_new_replay/raw"
RECORDED_REPLAY_DOMAIN_ID=96 bash scripts/run_full_sensor_replay.sh \
  --bag "$HOME/pp_new_replay/raw/closed_s3_prop_replay_det" --mode lidar \
  --output-root "$HOME/pp_new_replay/s3_results"
# 아래 AEB는 측정된 기준 미통과로 exit 1이 예상된다. 입력 부족은 exit 2다.
RECORDED_REPLAY_DOMAIN_ID=97 bash scripts/run_full_sensor_replay.sh \
  --bag "$HOME/pp_new_replay/raw/closed_s2_d14_aeb_replay_det" --mode aeb \
  --through-tick 4424 --output-root "$HOME/pp_new_replay/aeb_results"
```

이후 결과가 추가되었다면 `REPLAY_COMMIT`을 이번 PR 코멘트의 SHA로 지정한다. 각 output-root는 아직 없는 경로여야 하며, 동일 ROS domain의 다른 실행을 중단한다. 추출 전 archive MD5는 `47730a55e82442014969fc0f066a8e69`와 비교한다. Python MCAP reader로 읽으므로 재생 자체에 rosbag2 MCAP storage plugin은 필요하지 않다.

확인할 출력은 `FULL_SENSOR_RESULT passed/failed/inconclusive`, `ticks.csv`, `summary.json`이다. 각 summary는 판단 파일 47개의 SHA-256, 실제 import 경로, 원본 MCAP 해시, 입력 수, frame 준비, 실행 인수를 남긴다. 결과 커밋은 `git log -1 --format=%H -- results/full_sensor_replay_20261111`로 확인한다. 자체 커밋 SHA를 파일 내용에 순환해서 삽입하는 대신 실행 소스 해시와 Git 이력으로 연결한다.

## AEB에서 실제 발견한 남은 문제

첫 TTC는 4410, 정지는 4421이다. 4410–4420의 이동 중 11틱은 빈 objects 0, 응답 누락 0, zero-speed emergency 요청을 유지한다. 4421에서는 raw speed = -0.0023460661 m/s이므로 기존 `abs(speed)<0.1` 해제 조건 자체는 성립한다. 그러나 Fusion은 위치 미확인으로 ObjectArray를 보류하고, AEB는 `REPLY_DEADLINE:OBJECTS`로 result가 없다.

`aeb_brake_hold.py`의 `STOPPED`가 hold를 해제하면 `partial_aeb_trial.py:status()`의 hold-active 분기에서 대체 정지 Result를 만들지 않는다. 원래 result도 None이므로 마지막 publish 조건을 통과하지 못한다. 이 때문에 4421–4424는 AEB 응답이 없으며, 안전 TTC 3틱 해제가 아니다. 원본 속도에서 정지를 확인한 뒤 hold가 해제되는 동작과 응답 누락을 별도로 기록했다.

두 번의 독립 AEB 재생에서 627행 CSV가 바이트 단위로 같았다. 입력 수·barrier 검사가 모두 통과하므로 재생 입력 누락이나 CPU 경합으로 분류하지 않는다. 지정된 `fe5c7f7`을 바꾸지 않고 이 실패를 남긴다. 후속 구현에서는 정지 상태에서 위치 미확인 입력을 받을 때도 틱별 알려진 응답을 유지하는 정책을 정하고, 새 커밋으로 동일 bag을 재생한 뒤 CARLA 폐루프 시험을 진행해야 한다.

11/10 audit 273054–273070은 당시 LiDAR·TF 미녹화로 **판정 불가**를 유지한다. 이번 새 실행으로 과거 판정을 갱신하지 않는다. 김재원의 기준 A 14 m 새 녹화와 S3, S2 4.5/14 m proposed·LiDAR, 기준 A 4.5/8/14 m, R1/R2 CARLA 재시험은 별도 작업이다.
