# 김재원 전달용 — AEB 14 m 원본 확보 / 새 녹화 요청

아래 문구는 전달용 초안이며 이 작업에서 메시지를 발송하지 않았다.

> 재원님, 11/12까지 이용재 담당인 Fusion→AEB 원본 재생 검사에 아래 자료가 필요합니다.
>
> 먼저 **11/10 기준 A 14 m / map의 `closed_s2_d14_aeb_audit` 실행**과 같은 실행의 full/raw bag 또는 분할 파일이 원래 녹화 PC에 남아 있는지 확인 부탁드립니다. 공유된 `_det` bag에는 실제 LiDAR·TF·CameraInfo가 없습니다.
>
> 실행 식별 근거:
> - ROS 로그 폴더: `/home/rvlab/.ros/log/2026-11-10-21-51-49-743146-rvlab-MS-7B23-31528`
> - 시나리오: `/home/rvlab/pp_integ/scenarios/s2_parked_crossing_d14m.yaml`, S2 seed 1, trigger 14 m, 보행자 2 m/s, 기준 A/AEB, map 가림 입력.
> - 공유 bag: `closed_s2_d14_aeb_audit_det/closed_s2_d14_aeb_audit_det_0.mcap`.
> - 검사 틱 **273054–273070**, ego header stamp **1393.246225802–1394.046225813 s**.
> - 추적 초기화와 제동 해제까지 확인할 수 있도록 가능하면 **전체 272857–273367**을 부탁드립니다. 전체 ego stamp 범위는 **1383.396225655–1408.896226035 s**입니다. 부분 확보 시 적어도 273030부터의 선행 구간과 정지 후 구간을 포함해 주세요.
>
> 필요한 데이터는 **같은 실행의 `/ego/lidar/points`와 `/ego/state`**, `/tf`, `/tf_static`, `/ego/camera/front/camera_info`, 가능하면 `/ego/camera/front/image_raw`입니다. `.mcap`/`.db3` 분할 파일은 해당 실행의 것 전부와 `metadata.yaml`, `meta.yaml`, 당시 실행 명령·커밋·센서 설정 또는 저장된 `/carla_bridge` parameter dump를 함께 부탁드립니다. `/home/rvlab/pp_runs`, `/home/rvlab/pp_bags` 등에서 `_det` 외의 full/raw bag이나 다른 recorder 출력을 확인해 주세요. 현재 설정만 같은 것은 당시 설정의 근거로 사용하지 않겠습니다.
>
> **원래 PC에도 점군이 남아 있지 않으면**, control `c322bd0` + 수정 trial **`fe5c7f71044b6075a42b0c3632b164a4b0fbe182`**로 기준 A 14 m를 새로 실행·녹화 부탁드립니다. 옵션은 `p0_trial:=true response_grace:=true integration_recovery:=true method:=aeb occluder_source:=map`입니다. 준비된 아래 도구는 C3 설정·실행 ID·녹화 시각·커밋·센서 parameter dump·bag 해시를 남깁니다.
>
> 새 bag의 필수 녹화에는 **LiDAR, TF/정적 TF, 카메라 영상/CameraInfo, detections, ego, `/map/route`, `/map/zones`**가 모두 포함됩니다. `/map/static_obstacles`, `/planning/zone_info`, 기존 objects·Fusion/AEB 진단·속도 요청·제어 출력과 `/sim/events`, `/sim/gt/actors`도 함께 기록합니다. GT는 검사 구간 식별용이며 재생 중 판단 노드에 넣지 않습니다.
>
> 원본 또는 새 bag을 받으면 이용재 쪽에서 수정 Fusion→AEB를 재생해 틱별 CSV와 판정을 붙이겠습니다. 새 실행은 별도 ID로 기록하고, 과거 273054–273070 판정은 같은 실행의 원본을 검증했을 때만 갱신하겠습니다.

## 새 녹화 실행 준비

기존 CARLA 0.9.15 / Town10HD_Opt / ROS2 Humble / C3 GPU 실행 환경의 **원래 녹화 PC**에서 실행한다. CARLA 서버와 `~/pp_models/carla_c3_v1.pt`가 필요하다. 기존 작업 폴더는 유지하고 새 clone을 사용한다. 전달받은 최신 bundle의 `fix/recorded-replay-20261112` 브랜치에는 아래 준비 도구가 있다.

```bash
# 최신 전달 bundle을 tools에 clone한 뒤 실행. 기존 작업 폴더에는 checkout하지 않는다.
git clone -b fix/recorded-replay-20261112 /전달받은/troy-aeb-audit-followup.bundle "$HOME/pp_a14_tools"
TOOLS="$HOME/pp_a14_tools"
git clone --no-hardlinks "$TOOLS" "$HOME/pp_a14_fe5"
RUN="$HOME/pp_a14_fe5"
git -C "$RUN" switch --detach fe5c7f71044b6075a42b0c3632b164a4b0fbe182
NOTES="$HOME/pp_notes/aeb14_$(date -u +%Y%m%dT%H%M%SZ)"
mkdir -p "$NOTES"
python3 "$TOOLS/scripts/prepare_aeb14_workspace.py" --repo "$RUN" --manifest "$NOTES/workspace.json"
cd "$RUN"
source /opt/ros/humble/setup.bash
PRESENTATION_PYTHON=/usr/bin/python3 PRESENTATION_BACKUP_ROOT="$NOTES/install_backup" \
  bash scripts/install_presentation_trials.sh fe5c7f71044b6075a42b0c3632b164a4b0fbe182
colcon build --symlink-install --packages-select pp_msgs pp_bridge pp_detection pp_tracking pp_planning pp_safety pp_bringup pp_integration
source install/setup.bash
# CARLA 서버가 실행 중이고 기존 C3 Python/GPU 환경을 활성화한 뒤 시작한다.
python3 "$TOOLS/scripts/record_aeb14_retest.py" --repo "$RUN" \
  --workspace-manifest "$NOTES/workspace.json" --output "$NOTES/capture" --execute
```

이 조합은 중요하다. fe5의 개발 브랜치 자체에는 구형 bridge와 기본 YOLO 설정이 남아 있다. 준비 도구는 별도 checkout에서 control 소유 43개 파일을 c322bd0으로 맞추고, fe5의 수정 판단 노드를 보존한다. 사용자 수정이 있는 경로는 덮어쓰지 않는다. 따라서 Git HEAD와 실제 control/trial 파일 해시를 함께 기록한다. 이 작업 환경에서는 조합의 설치 검사·8패키지 빌드·launch 인자 조회를 통과했다. CARLA 주행은 실행하지 못했다.

녹화 도구는 recorder를 먼저 시작하고 15초 시작 대기를 주며, 0.1배속·seed 1·trigger 14 m·C3 설정으로 실행한다. 실행 중 `/carla_bridge` parameter dump를 저장하고, 종료 시 필수 토픽 누락을 확인한다. 준비만 할 때는 `--execute` 대신 `--prepare-only`와 새 출력 폴더를 사용한다. `prepared_not_recorded`는 녹화 성공이 아니다.

공유할 것은 `capture/` 전체다: `bag/`의 모든 분할 파일·metadata, `capture_manifest.json`, `carla_bridge.params.yaml`, 시나리오 YAML, launch/record 로그와 `workspace.json`. 큰 원본은 Git에 넣지 않고 공유 폴더에 업로드한다.

## 수신 후 이쪽에서 실행할 검사

현재 작업 브랜치의 빌드된 ROS 환경, 저장소 루트에서 실행한다. 새 녹화의 GT visible_pixels로 단일 아이의 첫–마지막 가시 틱을 검사 구간으로 선택한다. 복수 보행자이거나 GT가 없으면 자동으로 추정하지 않고 영상으로 확인한 `--start-tick/--end-tick`을 지정한다.

```bash
bash scripts/run_recorded_release.sh --bag /받은/capture/bag --mode aeb --scenario S2_14m \
  --source-label new_A14_retest --capture-manifest /받은/capture/capture_manifest.json \
  --visible-window --clock-from-ego --require-stop --output-root /새로운/결과/new_A14
```

구 audit의 같은 실행 원본을 받았으면 새 실행 명령 대신 다음을 사용한다. `--sensor-bag`에는 같은 실행의 full/raw bag 디렉터리 또는 분할 파일을 주며 여러 번 지정할 수 있다. 디렉터리의 모든 MCAP/DB3 분할을 함께 읽는다. 원본 ego의 **틱·stamp·모든 메시지 필드**가 같은지 확인하고, 점군의 header stamp를 바꾸지 않는다. CDR padding은 필드 값이 아니므로 ego 비교에서 제외하되 센서의 원래 CDR bytes는 그대로 전달한다.

```bash
bash scripts/run_recorded_release.sh \
  --bag /workspace/analysis_report/extracted/share_20261110_aeb_audit.tar/closed_s2_d14_aeb_audit_det \
  --sensor-bag /받은/동일실행/full_or_split_bag \
  --mode aeb --scenario S2_14m --source-label original_20261110_AEB14 \
  --start-tick 273054 --end-tick 273070 --clock-from-ego --require-stop \
  --output-root /새로운/결과/original_AEB14
```

TF/CameraInfo도 없는 원본이라면 실제 당시 parameter dump·설정 커밋·별도의 같은 실행 근거 파일을 확보한 뒤 [센서 근거 예시](sensor_context_evidence.example.json)를 채워 `--sensor-evidence /검증한/evidence.json`을 추가한다. Git의 현재 기본값만으로 이 파일을 만들지 않는다. 근거 파일 해시, 입력 bag 해시 연결, Git 설정 내용과 ROS parameter 일치를 확인한 경우만 상수를 복원한다. 점군은 이 옵션으로 만들 수 없다.

판정은 가시 구간의 빈 objects 0, 미발행과 빈 목록 구분, 실제 TTC 발생, 미발행 중 제동 유지, 전체 활성 제동 구간의 자유 속도 요청 0, 기록된 정지 시각까지 제동 유지와 해제 근거를 포함한다. `ticks.csv`, `summary.json`, 분할 입력이면 `sensor_alignment.json`을 확인한다. 원래 정책의 안전 TTC 3틱 해제도 이유·TTC·연속 틱을 검사한다. `--require-stop`은 이번 요청의 “정지까지 유지” 기준을 별도로 추가한다.
