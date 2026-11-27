# 빈 검출 점군 투영 생략 — 2026-11-27

기준 HEAD `5a14c2929341990a2ef3e48ac2508d6375c1ef71`, 작업 브랜치 `feat/yongjae-project-closeout-20261118`에서 P09의 다음 작업을 수행했다. 이전 미커밋 AEB 재생/계측 결과와 도구/진행 기록을 보존했다. 새 메일·리뷰·원격 변경은 없으며 [최신 요청](https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6916006715)의 작성자는 kkjjww62다. 원격 trial `d3037b5`, control `ef5a29c`, Drive 최신 관련 자료는11/16 taper CSV 그대로다.

## 변경

`fusion_distance_core.fuse`에서 정책, 입력 수신, 카메라, TF, 지면, 검출, 점 배열 검사를 모두 마친 뒤, 검출이 비어 있고 좌표가 모두 builtin float인 경우 기존과 같은 `Result(True, True, (), COMPLETE)`를 즉시 반환한다. 이 경우 지지점에 속할 box가 없으므로 점별 변환/높이/거리/투영을 생략한다. XYZ 해독과 점 배열 검증은 유지한다. NaN/Inf를 포함한 float cloud도 기존과 같은 빈 결과다. float 이외 입력은 기존 scalar 경로를 유지하며 큰 정수 변환의 OverflowError 등 기존 동작도 보존했다. 검출이 있는 경로와 부분 관측/양보/AEB hold/기한 정책은 변경하지 않았다.

`scripts/profile_recorded_fusion.py`는 기본적으로 소스가 같은 결과끼리만 비교한다. 최적화 비교에는 `--allow-source-change`로 변경한 소스의 정확한 집합을 명시해야 한다. 미신고/불필요한 신고/파일 집합 변경은 거절하고 baseline/current 해시를 저장한다. CSV 비교는 계속 시간3필드만 제외하며 출력39필드를 유지한다.

## 실제 검증

- `pp_tracking` 빌드 통과. 관련 단위93건(새 빈 검출4건 포함) 및 계측 도구5건 통과. 새 검사에서 missing/empty/unresolved 구분, 잘못된 camera/TF/ground/policy/layout, 큰 정수 예외, 비표준 좌표, float 극값과100개 고정 seed cloud를 기준5a14c29와 비교했다.
- 기존 pre-optimization checkpoint 기준1,000장면 결과/예외 동등성 통과. 기존 검출 있는 경로의 경계·지지점 회귀도 포함한다.
- Fusion ROS15건 및 AEB/부분 관측/Supervisor 통합 회복14건 통과. 누락/빈 목록/clock/TF/계산 deadline/불확실 객체 제동 유지와 복구를 확인했다.
- 같은 원본 센서627틱 재생/계측 통과. 입력 MCAP 해시 동일, 선언된 판단 소스 변경은 core1개뿐이다. **시간3필드를 제외한39개 CSV 필드가627행 모두 기존 결과와 일치**했다. 전체 CDR 바이트 비교는 아니다.
- TTC4410→4838의429틱 AEB 응답 누락/중복0, 속도0·긴급제동 유지. 정지4421부터418틱 hold. 실제 빈 objects334틱/미발행92틱/비어 있지 않은3틱으로 이전과 같다. 해제 이벤트는 없으며 해제 조건 검증은 이번 원본 replay 범위에 없다.

## 원본 센서 시간 비교

같은 호스트의 순차 실행 관측값이며 계측 비용을 포함한다. 한 프레임의 활성 drain 호출 시간을 합산했다. 다음 수치는 Fusion 콜백 범위이고 source 읽기·DDS/입력 대기·YOLO·Risk·AEB·control·CARLA를 포함하지 않는다.

| 입력 | 평균 ms 전→후 | p95 ms 전→후 | 50ms 초과 전→후 |
|---|---:|---:|---:|
| 빈 검출539틱 | 228.922 → 16.984 | 265.783 → 25.681 | 539 → 0 |
| 검출 있음88틱 | 244.747 → 235.444 | 277.743 → 255.124 | 88 → 88 |
| 전체627틱 | 231.143 → 47.645 | 265.783 → 237.617 | 627 → 88 |

빈 검출 구간의 최대값도372.814→44.005ms이며 이번539틱에서50ms 초과0이다. 검출 있는88틱의 알고리즘은 그대로이므로 그 구간의 측정 변동을 최적화 효과로 해석하지 않는다. 전체 p95 237.617ms 및88틱 초과가 남아 **전체50ms/20Hz는 미완료**다. 중첩 구간의 wall/thread CPU와 모든 프레임 수치는 [profile.json](profile.json), 전후 통계는 [comparison.json](comparison.json)에 있다. 이 결과로 새 차량 궤적·충돌·범퍼 여유를 검증했다고 주장하지 않는다.

## 원본과 재현

[Drive 원본](https://drive.google.com/file/d/1zuvG8QgxaULVG-SWOR3BlE1xH0YKXv2M/view) `pp_share/pp_runs/integ/share_20261111_replay.tar`의 `closed_s2_d14_aeb_replay_det`를 사용했다. MD5 `47730a55e82442014969fc0f066a8e69`, archive SHA-256 `1f0d2318c6ab363b073376b1560927f90641aa16e7273bd1501052690bdb7d63`. 로컬 원본은 `/home/jaey/pp_notes/aeb_replay_20261127/raw/`에 있다. 자기 clock/TF/RGB/CameraInfo/LiDAR/검출/zone_info를 입력했고 기록된 objects/AEB 진단/control 출력은 입력으로 쓰지 않았다. 이전 [계측 기준](../fusion_recorded_profile_20261127/README.md)과 원본/설정/제공자를 유지했다.

저장소 루트에서 실행했다. out 경로는 재실행 시 새 경로로 바꾼다.

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select pp_tracking --event-handlers console_cohesion+
source install/setup.bash
export PYTHONPATH="$PWD/src/pp_planning:$PWD/src/pp_tracking:$PWD/src/pp_safety:/home/jaey/pp_notes/closeout_20261118/runtime/src/pp_integration:${PYTHONPATH:-}"
export ROS_DOMAIN_ID=99 ROS_LOCALHOST_ONLY=1 PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
export ROS_LOG_DIR=/home/jaey/pp_notes/aeb_replay_20261127/empty_detection_work/ros_logs
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/scripts/fastdds_local.xml"
/usr/bin/python3 -m unittest discover -s src/pp_tracking/test -p 'test_*.py' -v
/usr/bin/python3 -m unittest discover -s scripts -p test_recorded_fusion_profile.py -v
/usr/bin/python3 scripts/check_fusion_projection_equivalence.py --output /home/jaey/pp_notes/aeb_replay_20261127/empty_detection_work/equivalence.json
/usr/bin/python3 scripts/check_fusion_ros.py --output-root /home/jaey/pp_notes/aeb_replay_20261127/empty_detection_work/fusion_ros
/usr/bin/python3 scripts/check_integration_recovery_ros.py --output-root /home/jaey/pp_notes/aeb_replay_20261127/empty_detection_work/recovery_ros
/usr/bin/python3 -u scripts/profile_recorded_fusion.py \
  --bag /home/jaey/pp_notes/aeb_replay_20261127/raw/closed_s2_d14_aeb_replay_det \
  --baseline results/fusion_recorded_profile_20261127 \
  --allow-source-change src/pp_tracking/pp_tracking/fusion_distance_core.py \
  --output-root /home/jaey/pp_notes/aeb_replay_20261127/empty_detection_work/recorded_profile
```

[재생 summary](summary.json)·[CSV](ticks.csv), 검사 로그와 ROS JSON, [검증·소스/산출물 해시](validation.json)를 저장했다. 원본/인증/build/install/임시 index는 포함하지 않는다. 다음은 검출 있는88프레임의 scalar 변환/투영을 대상으로 경계·부동소수점·지지점 동등성을 확인하며 개선한다. P05 실제 geometry/clock과 P02 CARLA 의존은 남아 있다. 커밋·푸시·PR 댓글은 만들지 않았다.
