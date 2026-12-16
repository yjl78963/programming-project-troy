# B: 옆 가림 정지 거리 허용 오차 (2026-11-17)

최신 [kkjjww62의 S3 분석](https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6916006715)의 A→B→속도 실험 순서에 따라 B를 구현했다. 신규 작업은 B 한 건이다. 선행 A는 현재 로컬 구현을 재검증해 별도 커밋 `c616273e44a397f515d0efb60b0145553b9d4f8a`로 보존했다. 둘 다 명시적 시험 옵션이며 기본 동작은 기존과 같다.

## 조회·기준·범위

- 작업 폴더 `/home/jaey/programming-project-troy-reclone-20261117`, 로컬 브랜치 `feat/yongjae-s3-preview-20261117`, 원래 기준 `e4673b7d68496065e14f5c1126013873575ef5ea`.
- remote `https://github.com/yjl78963/programming-project-troy.git`. PR3 연결 원격 브랜치는 `feat/yongjae-prototype-checkpoint`다. 게시 전 remote head는 e4673b7, control head는 ef5a29c였고 새 요청/커밋을 발견하지 못했다. PR3은 닫힌 상태이며 재개하지 않는다.
- 원격 `origin/feat/jaewon-control:docs/commit_map_20261116.md`로 cb15635→e4673b7, c322bd0→b9975a4, 490797a→d6c8dc3, f0494eb→aa6f5fa를 확인했다.
- Gmail 검색 21개·다음 페이지 없음. 최신 요청 알림의 From과 GitHub 실제 코멘트 작성자 kkjjww62를 대조했다. 새 확정 기한 없음. 순서: B→크리프 속도 실험(김재원 시나리오/오프셋/기준 시간 선행)→반복 누락 정책 등 기존 후속.
- Drive `pp_runs` 56개는 직전 목록 대비 추가/크기·ModTime 변경/누락0. rclone의 인증 config 저장 오류는 있었으나 lsf/lsjson 조회는 성공했다. 이미 받은 원본을 재사용하고 무관한 bag·모델은 받지 않았다.
- `scripts/check_presentation_ros.py`, `scripts/prepare_isolated_integration.py`, `scripts/presentation_baseline.json`의 기존 control SHA 정비는 작업 시작 시 diff 그대로 남기며 이번 커밋에서 제외한다.
- AGENTS.md는 새 clone·상위 경로에 없었다. 기존 원본 폴더에서 pull/reset/switch하지 않는다.

## 구현

`occlusion_envelope_tolerance:=true`가 Risk adapter의 `occlusion_distance_tolerance=1.0`을 선택한다. 기본은0이며 값은 최대1m 및 stop_margin의 절반 이하다. `occlusion_preview:=true`와 함께 A+B를 선택한다.

- 옆 가림(lateral_gap>0)의 필요한 정지 거리 `v*t_r+v²/(2a)`가 usable+허용거리 이내일 때 현재 cap을 목표로 계속 요청한다. cap 자체를 높이지 않는다.
- 크리프 floor가 cap을 올린 구간은 그 floor 속도의 동등 정지 거리 예산에 같은 허용 거리를 적용한다.
- 통로 차단(lateral_gap=0)은 기존 판정 유지. 보행자/TTC·규칙 정지·입력 누락·센서 이상 우선 처리 유지.
- 한계를 넘는 초과·비유한 입력은 계속 정지한다. 설정은 실행 중 변경하지 못하며 되감기 후 재생성되는 coordinator에도 설정을 보존한다.
- 진단에 tolerance 값과 현재 틱에서의 적용 여부를 기록한다.

변경: `occlusion_creep.py`, `presentation_creep_risk.py`, `presentation_trial.launch.py`, `replay_occlusion_preview.py`; 신규 `test_envelope_tolerance.py`, `check_envelope_tolerance_ros.py`; 본 문서 및 결과 자료.

## 실제 검증

ROS2 Humble, 새 clone build/install 및 실제 source import를 사용했다. control 제공자는 b9975a4의 격리된 `/tmp/troy-s3-runtime/src/pp_integration`을 사용하며 context/risk_ctx/fusion_ctx 3파일 hash가 presentation baseline과 일치했다. 제공자 준비 명령은 [선행 A 문서](occlusion_preview_20261117.md)에 있다.

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export PYTHONPATH="$PWD/src/pp_planning:$PWD/src/pp_tracking:$PWD/src/pp_safety:/tmp/troy-s3-runtime/src/pp_integration:$PWD/scripts:${PYTHONPATH:-}"
export PYTHONDONTWRITEBYTECODE=1 ROS_DOMAIN_ID=98 ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR=/tmp/troy-tolerance-ros-logs
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/scripts/fastdds_local.xml"
python3 -m unittest discover -s src/pp_planning/test -p test_envelope_tolerance.py
python3 -m unittest discover -s src/pp_planning/test -p 'test_occlusion*.py'
python3 -m unittest discover -s src/pp_planning/test -p test_risk_core.py
python3 -m unittest discover -s src/pp_planning/test -p test_risk_integration.py
python3 scripts/check_envelope_tolerance_ros.py --output /tmp/troy-tolerance-results/ros.json
python3 scripts/check_occlusion_preview_ros.py --output /tmp/troy-tolerance-results/preview_ros_regression.json
export ROS_DOMAIN_ID=99 ROS_LOG_DIR=/tmp/troy-tolerance-bag-logs
python3 scripts/replay_occlusion_preview.py \
  --bag /tmp/troy-s3-inputs/extracted/closed_s3_prop_replay_det \
  --output /tmp/troy-tolerance-results/bag --synchronized --distance-tolerance 1
```

재실행할 때는 새 출력 경로를 사용하며 기존 결과를 덮어쓰지 않는다.

| 검사 | 결과 |
|---|---|
| 순수 로직 | 14+52+20+20=106 PASS, 신규14 포함 |
| 실제 ROS | 신규9 + A 회귀7 =16 PASS |
| launch | preview/creep/tolerance 8조합 + 잘못된 flag 거부 =9 PASS |
| 원본 bag | 830/830틱, 양쪽 Risk 응답 틱당1개, 누락/중복0 |
| 선택 입력 | clock/ego/camera/LiDAR/ZoneInfo/ObjectArray 각830, route/zones 각1 |
| Health | 원본 camera/LiDAR로 실제 계산, 830틱 정상 |
| S3 접근38–52.6m | 같은 기록 궤적에서 emergency13→0 |
| 허용 오차로 해제된 emergency | 전체14틱, 최대 초과 정지 거리0.6519957133m≤1m |
| 보호 조건 | 추가 emergency0, 일반 목표 증가0, 해제 틱의 목표≤기존 cap |

## 원본 자료와 해석 범위

`gdrive:pp_share/pp_runs/integ/share_20261111_replay.tar` (4,748,974,080B, ModTime2026-11-11T03:35:23.590Z)의 원본 `closed_s3_prop_replay_det`를 실제 ROS 메시지로 재생했다. archive MD5 `47730a55e82442014969fc0f066a8e69`는 선행 검증에서 저장소의 다운로드 manifest와 일치했다. 녹화는 control c322bd0/trial490797a이며 최신 cb1/taper 전체 bag과 구분한다.

같은 실행의 원본 clock·ego·센서 메시지를 그대로 사용하고, 기록된 ZoneInfo/ObjectArray를 Risk 단계 입력으로 사용했다. 기존 Risk/target/control 출력은 입력으로 재생하지 않았다. CDR/헤더 값은 보존하되 틱별 입력을 준비한 뒤 ego를 보내므로 원래 DDS 순서·실시간 성능 검증은 아니다. LiDAR/Fusion을 재계산하는 end-to-end 시험도 아니다.

요청에 지정된 `share_20261111_csv.tar.gz`의 `closed_s3_prop_cb1.csv`와 `closed_s3_prop_taper.csv`는 기존 다운로드를 보존했다. 최신 동일 실행 full bag은 목록에서 발견하지 못했다.

## 남은 사항

실제 CARLA 주행의 S3 emergency0·감속≤3m/s², S2 proposed4.5/8/14m 충돌0·범퍼 정지 여유≥2m는 미검증이다. 고정 ego 궤적의 재생 수치로 이 조건을 통과했다고 주장하지 않는다. 로컬 CARLA 서버를 찾지 못해 이번에는 실행하지 않았다. 김재원의 기존 성공 조건에서 A+B를 명시적으로 선택해 새 주행을 확인해야 한다. 크리프 상향·reaction_time 조정·정책 기본값 변경은 이번 범위가 아니다.

검증 결과는 `results/envelope_tolerance_20261117/`에 보존한다. 선행 A의 기존 실패/탐색 기록도 그대로 보존했고 게시 전 CSV 줄바꿈만 LF로 정리해 셀 값 동일성을 확인했다. 인증 정보·원본 대용량 bag은 커밋에 넣지 않는다.
