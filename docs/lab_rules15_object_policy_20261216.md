# rules15 후속 설치·원본 재생·연구실 실행

**최신 확정 결과:** [13166a5 최종8종·회귀 복구·지연·재개](rules15_continuation_closeout_20261216.md). 이전 단계 수치는 해당 소스 당시 결과다.

최신 후속은 [현재 측정 연속성 보완과 재검증](rules15_lidar_continuation_20261216.md)을 따른다. 이 문서의 이전 실패·환경 기록은 해당 버전 당시 결과다.

**현재는 검토용 Draft다. 원래 장기 정지 해결·원본 이동 허용 요청·실주행이 검증되지 않았다. 원본 gate를 통과하기 전 연구실 재시험용 통과본으로 취급하지 않는다.**

## 설치

기존 작업 폴더와 결과를 보존하고 ROS2 Humble/Python3.10 환경의 새 터미널에서 진행한다. 현재 main 최신본과 자동 결합하지 않는다. 이 브랜치는 PR6 위의 비교 가능한 후속이며 선행 PR와 최신 main 통합 리뷰는 별도다.

```bash
git clone --branch feat/yongjae-object-evidence-20261216 https://github.com/yjl78963/programming-project-troy.git "$HOME/pp_rules15_policy_ws"
cd "$HOME/pp_rules15_policy_ws"
git rev-parse HEAD
git status --short
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
export PYTHONDONTWRITEBYTECODE=1
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=121
export PYTHONPATH="$PWD/src/pp_tracking:$PWD/src/pp_planning:$PWD/src/pp_safety:$PWD/src/pp_integration:$PWD/scripts:${PYTHONPATH:-}"
python3 -B scripts/check_uncertainty_local.py --output "$HOME/pp_runs/integ/rules15_policy_checks_20261216_01"
```

출력이 이미 있으면 새 번호 경로를 쓴다. 실제 ROS 연결은 다음처럼 별도 확인한다. 아래 검사는 합성 ROS 센서이며 원본 bag/새 CARLA 검증이 아니다. 원본 replay를 대신하지 않는다.

```bash
python3 -B scripts/check_observation_hold_ros.py --output "$HOME/pp_runs/integ/rules15_policy_ros_20261216_01/base_hold.json"
python3 -B scripts/check_observation_hold_ros.py --rule --output "$HOME/pp_runs/integ/rules15_policy_ros_20261216_01/rule_hold.json"
python3 -B scripts/check_hold_pipeline_ros.py --partial --failure spread --output "$HOME/pp_runs/integ/rules15_policy_ros_20261216_01/spread.json"
python3 -B scripts/check_hold_pipeline_ros.py --partial --rule --failure truncated --output "$HOME/pp_runs/integ/rules15_policy_ros_20261216_01/truncated_rule.json"
```

기존 Health/estop/MRM/MRC·실제 보행자 보호 검사는 로컬 suite 및 기존 `check_response_recovery_ros.py`, `check_followup_ros.py`의 해당 환경 실행으로 확인한다. 이번 클라우드 환경에서는 ROS 실행을 못 했다. 실패하면 로그/소스 SHA를 보존하고 멈춘다.

## SSD 입력과 출처

`TROY_ORIGINAL_ROOT`는 SSD의 실제 마운트 경로에서 `pp_archive/2026-12_bags/rules13_pr5b_20261216` 디렉터리를 가리키게 설정한다. 이 문서에는 그 실제 경로가 아직 없다. `TROY_CAPTURE_ROOT`는 같은 실행의 capture.json·파라미터 덤프·scenario.yaml이 있는 기존 연구실 폴더다. Drive에서 55GB를 새로 전송하는 선행 조건을 추가하지 않는다.

```bash
TROY_ORIGINAL_ROOT=/실제_SSD_마운트/pp_archive/2026-12_bags/rules13_pr5b_20261216
TROY_CAPTURE_ROOT="$HOME/pp_final_runs/rules13_pr5b_20261216"
TROY_REPLAY_ROOT="$HOME/pp_runs/integ/rules15_policy_replay_20261216_01"
findmnt --target "$TROY_ORIGINAL_ROOT"
ls "$TROY_ORIGINAL_ROOT/s2_norule/bag/metadata.yaml"
mkdir -p "$TROY_REPLAY_ROOT"
```

원본은 읽기 전용으로 사용한다. 출력·index·프로필은 TROY_REPLAY_ROOT에만 만든다. bag 전체 파일 SHA는 capture의 원래 SHA와 비교하고 replay 뒤 다시 확인한다. metadata의 split 파일 목록·필수 토픽도 대조한다. 소형 계획/해시는 `results/rules15_20261216/original_replay_plan.json`에 있다. 원본을 찾지 못하거나 topic/TF/CameraInfo가 없으면 차단 상태를 기록하며 기본값으로 만들어 채우지 않는다.

재생 domain은 실제 CARLA/브리지와 분리한다. 위 121도 예시이며 이미 사용 중이면 다른 미사용 domain을 고른다. 재생기는 판단 publisher를 만들기 전에 해당 domain의 입력/제어 publisher가 없는지 확인하고 충돌 시 중단한다. 기존 실행을 임의 종료하지 않는다. 새 CARLA 수집의 domain 97과 혼용하지 않는다.

## 첫 원본 재입력: S2 규칙 끔

먼저 실제 덤프를 바탕으로 재생 프로필을 만든다. 현재 수신 자료에는 Fusion/Health runtime 전체와 측정 지면/발 근거가 없다. 아래 `ground-z 0`은 **명시한 재구성 가정**이며, 생성 프로필도 `declared_profile_not_original_condition_verified`다. 원래 조건의 검증 완료로 승격하지 않는다. 해당 가정의 결과는 별도 출력으로 보존한다.

```bash
python3 -B scripts/prepare_uncertainty_replay.py \
  --capture-dir "$TROY_CAPTURE_ROOT/s2_norule" --ground-z 0 \
  --output "$TROY_REPLAY_ROOT/s2_norule.runtime.json"
python3 -B scripts/replay_uncertain_policy.py \
  --bag "$TROY_ORIGINAL_ROOT/s2_norule/bag" \
  --capture "$TROY_CAPTURE_ROOT/s2_norule/capture.json" \
  --runtime "$TROY_REPLAY_ROOT/s2_norule.runtime.json" \
  --allow-declared-profile --evaluation-start-tick 84664 \
  --output "$TROY_REPLAY_ROOT/s2_norule_declared"
```

84664는 해당 원본의 잘림 표본 시작이다. 실제 횡단 종료 경계는 평가 기록으로 따로 확정해야 한다. 평가 경계/GT는 노드 입력에 넣지 않는다. 도구는 그 tick부터 입력을 잘라 시작하지 않고 **원본 시작부터 인과적 prefix 전체**를 재생한다. 지정 tick은 출력 평가 선택에만 사용한다. 이 기록 검출 재사용 시험에서 C3는 재추론하지 않는다.

`ticks.jsonl`에는 같은 tick/stamp의 객체 품질·최근 anchor/속도/근거·A/B/C/D·Risk 요청/긴급 여부·Supervisor 목표/모드·Health·전환 이유를 남긴다. `ticks.csv`와 `summary.json`에는 연속 0속도 요청 시간, 사유별 건수, 첫 이동 허용 요청, 마지막 1초 요청 상태, 지연 평균/p50/p95/최대·누락률을 남긴다. 기존 Object/Risk/target/control 출력은 재발행하지 않는다. `input_plan.json`은 입력 해시·모델·소스·설정·재계산 범위를 기록한다. 큰 파생 CDR index는 기본 삭제하며 필요할 때만 `--keep-index`로 남긴다.

선언 조건 재생은 이동 요청이 나와도 원본 조건 gate가 아니다. 원본 gate는 같은 실행의 실제 parameter dump·launch·모델/기하 근거를 hash-bound 프로필로 확보한 뒤 확인한다. `same_run_parameter_dump_and_launch_verified`라는 이름만 수동으로 바꿔서는 안 된다. 검증 근거 파일과 bag binding 및 실제 설정 검토가 필요하다.

`summary.offline_delivery_gate=false`, 이동 허용 요청 없음, 응답 누락, 또는 마지막 1초 다시 정지이면 통과본이 아니다. exit2는 차단/실패/원본 조건 미검증 상태이며 summary를 확인한다. exit0도 고정 ego 궤적의 요청 검증이지 실제 재출발·완주가 아니다.

## 규칙 켬·버스290·S6·lap_kids

각 case에서 원본/capture/profile/output만 해당 case로 바꾸고 `--rules --scenario "$TROY_CAPTURE_ROOT/<case>/scenario.yaml"`을 명시한다. 현재 확인한 녹화 명령은 `/perception/rule_detections`를 기록하지 않았다. 실제 bag metadata에도 없으면 전체 rule 재계산은 차단된다. 원본 RGB와 당시 rule 모델/설정으로 검출을 다시 계산한 입력을 따로 준비하거나 해당 입력을 기록한 새 실행이 필요하다. 그 시험은 C3 기록 검출 재사용/규칙 검출 재추론 여부를 구분한다. 옛 rule_status/Risk/control을 새 판단 입력으로 사용하지 않는다.

전체 규칙 재생과 구분한 기초 Fusion/Risk 진단이 필요하면 `--base-risk-only --allow-declared-profile`을 쓴다. 이는 선언한 별도 조건이고 원래 S6 3초 정지/저속 통과, 버스290, lap_kids 합격이나 원본 gate를 충족하지 않는다.

S6 회귀는 같은 SSD bag을 코드 `7da9a8a`와 `ed14cd6`에 각각 넣어 비교해야 한다. 별도 worktree/각각의 빌드와 같은 프로필·동일 계측·동일 입력 SHA를 사용한다. 서로 다른 rules13/rules15 bag의 성공/실패 차이만으로 회귀라고 단정하지 않는다. 수정본과의 비교도 같은 입력으로 추가한다.

## B 판단의 근거가 없을 때

`uncertainty_bounds_contract` 기본 경로는 빈 문자열이다. **현재 실제 검증 계약 파일은 없다.** 검증 없이 허용 경로/수치를 채워 통과시키지 않는다. 최근 ID/깊이의 대응과 실제 위치 오차·속도 상한·지면/캘리브레이션 유효 범위를 원본에서 검증하고 리뷰한 뒤에만 별도 계약을 사용할 수 있다. 계약 파일과 두 검증 근거의 해시·현재 및 anchor 당시의 기하 모델 일치가 모두 필요하다. 불확실 객체의 신원이 없는 경우에는 계약만 추가해도 자동 해제되지 않는다. 새 근거/재식별/통로 관측 정책이 더 필요할 수 있다.

## 원본 gate 이후 새 CARLA

현재 이 단계는 미실행이다. 원본의 이동 허용 요청이 나오지 않으면 아래 단계로 넘어가 통과를 주장하지 않는다. 5060Ti/연구실 환경의 GPU·ROS Docker·CARLA 0.9.15 준비와 C3/rule 모델 해시를 먼저 확인한다. 기존 결과·actor·서버를 임의로 지우지 말고 해당 실험에서 소유한 실행만 관리한다.

새 rate=1 조건은 기존 rate=.1과 다른 batch다. S2와 원래 bus290을 우선 실행하고 이어 S6·lap_kids·소품 대조·보호 회귀를 진행한다. 각 결과 경로는 새로 만든다. 예:

```bash
python3 -B scripts/run_rule_capture.py --case custom \
  --scenario "$TROY_CAPTURE_ROOT/s2_norule/scenario.yaml" --rule-stops false \
  --output "$HOME/pp_runs/integ/rules16_policy_rt1_20261216_01/s2_norule" \
  --carla-root "$HOME/carla" --realtime-rate 1 --half false --render-quality Epic --video
python3 -B scripts/run_rule_capture.py --case custom \
  --scenario "$TROY_CAPTURE_ROOT/lap290_a/scenario.yaml" --rule-stops true \
  --output "$HOME/pp_runs/integ/rules16_policy_rt1_20261216_01/lap290_a" \
  --carla-root "$HOME/carla" --realtime-rate 1 --half false --render-quality Epic --video
```

S2는 실제 횡단 종료 후 5초 이내 재출발·완주, 버스290/S6는 장기 정지 없는 완주, S6는 3초 정지·기존 저속 통과 회귀, lap_kids는 기존 정지 해소·완주를 각각 확인한다. 충돌0·스쿨존30km/h 초과0도 별도 확인한다. 선언한 배속과 실제 wall/sim 진행 비율을 구분한다. 수집 exit0, review 완료, 충돌0만으로 합격 처리하지 않는다.

지연 비교는 같은 장비·모델·시나리오·seed·배속·계측 설정에서 한다. `TROY_PIPELINE_TIMING_DIR`를 쓰면 비교 양쪽 모두 새 계측 경로와 동일 설정을 사용한다. 기존 timing-off rules15와 새 timing-on 결과를 직접 성능 개선으로 비교하지 않는다. 새 collector는 `/planning/uncertainty_status`와 `/perception/rule_detections`도 기록한다. 이 토픽 추가는 평가 기준을 바꾸지 않는다.

## 기록과 재개

대형 bag·영상·로그는 `pp_share/pp_runs/integ/<새 경로>`에, 소형 표·코드·검증 요약은 저장소 `results/`, `scripts/`, `docs/`에 둔다. 실행 SHA·scenario/seed·설정·모델 해시를 남긴다. 구현은 push하되 원본/실주행 검증 전 Draft와 main 통합 보류를 유지한다. 담당 김재원·이용재, 실제 연구실 실행 시각은 협의 필요다.

중단 뒤 첫 작업은 실제 SSD 경로를 설정하고 위 **S2 프로필 생성/원본 재입력 명령**을 수행하는 것이다. 경로를 아직 모르면 [체크포인트](progress/rules15_object_policy_20261216.md)의 차단 상태에서 이어간다. 전체 이력을 다시 조사할 필요는 없다.
