# 실제 센서 Fusion 처리시간 — 2026-11-27

P09의 다음 단계로 원본 센서 재생 계측 도구를 추가하고 실제 AEB bag627틱에 적용했다. 원격 trial `d3037b5`, control `ef5a29c`, 작업 브랜치 `feat/yongjae-project-closeout-20261118`, 기준 HEAD `5a14c2929341990a2ef3e48ac2508d6375c1ef71`이다. [최신 요청](https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6916006715)의 작성자는 kkjjww62이며 새 프로젝트 알림/리뷰/원격 변경은 없었다. Drive pp_runs의 최신 관련 파일도11/16 taper CSV 그대로다. 새 CARLA 실험/전면 외곽/전체 pipeline 계측 자료는 확인되지 않았다.

## 변경

`scripts/profile_recorded_fusion.py`가 기존 원본 재생기에 계측 wrapper를 한시적으로 적용한다. 원본 bag이나 운용 노드는 변경하지 않는다. 세션·tick·stamp별로 **모든 활성 drain 호출**과 재시도를 합산하고 wall=`perf_counter_ns`, CPU=`thread_time_ns`를 함께 남긴다. idle timer 호출은 제외한다. XYZ 해독, core update, 점군 투영/지지점, finish/publish를 구분한다. `drain`은 다른 구간을, `core update`는 투영을 포함하므로 표의 시간을 더하지 않는다. 빠진 stage는 프레임별0으로 집계하며 p95는 nearest rank다.

새 단위검사는4건으로 중첩 시간/재시도/세션 분리, 예외 전파, p95 경계, 시간만 다른 CSV 허용 및 출력 차이/중복 틱 거절을 확인했다. 최초 읽기 전용 샌드박스에서는 임시 CSV 생성이 막혔고 파일 쓰기 허용 후4건 통과했다. 실제 원본 재생으로 wrapper 연결과627프레임 계측 완결성도 확인했다.

## 원본 입력과 기준 출력

[Drive 원본](https://drive.google.com/file/d/1zuvG8QgxaULVG-SWOR3BlE1xH0YKXv2M/view) `pp_share/pp_runs/integ/share_20261111_replay.tar`의 `closed_s2_d14_aeb_replay_det`를 사용했다. archive MD5 `47730a55e82442014969fc0f066a8e69`, SHA-256 `1f0d2318c6ab363b073376b1560927f90641aa16e7273bd1501052690bdb7d63`이다. 앞선 AEB 원본 검증에서 확보한 파일을 재사용했다.

원본 MCAP 해시와 Python 판단 소스47개는 [계측 전 AEB 결과](../aeb_original_replay_20261127/README.md)와 일치한다. 설정/제공자 해시도 같고 기존 결과 파일을 보존했다. 기록된 clock·TF·RGB·CameraInfo·LiDAR·검출·zone_info를 입력하고 objects/AEB 진단/control 출력을 입력으로 쓰지 않는다. ROS Humble/현재 install/동일 replay 제공자와 네이티브 MCAP reader를 사용했다.

## 실제 측정

- 4212–4838의627틱 모두 완료, 활성 drain627회. 실제 cloud는29,654–31,196점이다. 합성 cloud/부분 표본이 아니다.
- `RECORDED_FUSION_PROFILE passed`, exit0. 원본 일치·전 프레임 계측/완료·기존 CSV 의미 일치 등5개 검사 통과. 재생기의9개 입력/AEB 검사도 모두 통과했다.
- 기존627행과 **시간 필드3개를 제외한39개 CSV 필드가 전부 일치**, 차이0행. 전체 ROS CDR 바이트 비교는 아니다. 새 AEB도 TTC4410→4838의429틱 응답 누락/중복0, 정지4421부터418틱 hold 유지.

| 구간 (중첩 포함) | 평균 ms | p95 ms | 최대 ms | 50ms 초과 틱 |
|---|---:|---:|---:|---:|
| 활성 drain 누적 | 231.143 | 265.783 | 372.814 | 627 |
| XYZ 해독 | 4.262 | 6.528 | 30.027 | 0 |
| core update (투영 포함) | 224.391 | 257.913 | 364.483 | 627 |
| 점군 투영·지지점 | 224.077 | 257.489 | 364.041 | 627 |
| finish/publish | 0.383 | 0.536 | 0.986 | 0 |

검출 입력이 빈539프레임도 drain p95 265.783ms, 투영/지지점 평균221.875ms였다. 빈 입력 프레임 중10개는 이전 미확정 box의 소실 대기이므로 정상 EMPTY_DETECTIONS 출력529개와 구분한다. 실제 검출이 있는88프레임의 drain p95는277.743ms다. 별도 CPU 통계와 모든 프레임 수치는 [profile.json](profile.json)에 있다.

**현재 원본 입력에서도 Fusion 50ms 목표는 미달이다.** 가장 큰 비용은 fuse의 점군 투영/지지점 처리다. 계측 wrapper/시계 호출도 실제 deadline에 영향을 줄 수 있으며, 이번 실행에서는 시간 외39필드가 기존과 일치했다. 이번 수치는 현재 호스트의 계측 포함 관측값으로 WCET 보장이 아니다. source 읽기·콜백 사이 입력/DDS 대기·YOLO·Risk·AEB·제어·CARLA는 포함하지 않아 전체 pipeline20Hz나 충돌 회피 성능으로 쓸 수 없다.

## 실제 실행 명령

저장소 루트에서 실행했다. output-root는 매번 새 경로여야 한다.

```bash
PYTHONDONTWRITEBYTECODE=1 /usr/bin/python3 -m unittest discover -s scripts -p test_recorded_fusion_profile.py -v
source /opt/ros/humble/setup.bash
source install/setup.bash
export PYTHONPATH="$PWD/src/pp_planning:$PWD/src/pp_tracking:$PWD/src/pp_safety:/home/jaey/pp_notes/closeout_20261118/runtime/src/pp_integration:${PYTHONPATH:-}"
export ROS_DOMAIN_ID=99 ROS_LOCALHOST_ONLY=1 PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
export ROS_LOG_DIR=/home/jaey/pp_notes/aeb_replay_20261127/fusion_profile_ros_logs
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/scripts/fastdds_local.xml"
/usr/bin/python3 -u scripts/profile_recorded_fusion.py \
  --bag /home/jaey/pp_notes/aeb_replay_20261127/raw/closed_s2_d14_aeb_replay_det \
  --baseline results/aeb_original_replay_20261127 \
  --output-root /home/jaey/pp_notes/aeb_replay_20261127/fusion_profile
```

## 다음 최적화

빈 검출에서 불필요한 점별 투영을 피할 수 있는지 먼저 검토한다. 기존 입력/정책/카메라/TF/ground/layout 검증과 부분 관측·빈 목록·hold 의미를 보존해야 한다. 검출 있는 프레임에는 현재 scalar 변환과 batch 계산의 경계/부동소수점/지지점 동등성 검증이 필요하다. 최적화는 이번 작업 범위에 넣지 않았으며 P09 전체/50ms/20Hz는 미완료다. P05의 같은 실행 전면 외곽·전체 pipeline monotonic 자료, A/B·크리프 CARLA도 대기다.

[재생 summary](summary.json), [627행 CSV](ticks.csv), [실행 로그](execution.log), [검사·해시·환경](validation.json)을 보존한다. 원본 archive/MCAP·임시 index·인증 정보는 저장소에 포함하지 않았다. 로컬 파일만 갱신했고 커밋·푸시·PR 댓글은 만들지 않았다.
