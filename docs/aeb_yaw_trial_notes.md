# 출발 yaw 순간값으로 인한 AEB 요청 누락 — 11/09 반영

근거: [PR #3의 기준 A 실제 폐루프 보고](https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6737166395). control f0494ebe + PR 1d2577d, S2 4.5m·conf 0.7·0.1배속 락스텝에서 음수 속도 보정과 사전검사는 통과했지만 출발 순간 yaw_rate −0.014 rad/s가 기존 0.01을 넘었다. AEB는 PLANAR_CONSTANT_HEADING_MODEL_EXCEEDED 상태만 발행했고, Supervisor는 0.8초 뒤 INPUT_MISSING:aeb_baseline으로 latch됐다. 이것은 팀원의 실행 보고이며 원본 CSV/영상은 아직 받지 않았다.

## 이번 변경

`aeb_straight_trial.yaml`에서 **max_yaw_rate=0.05 rad/s**만 지정한다. 기존 aeb_baseline.yaml 다음에 적용하며 `presentation_trial.launch.py`의 AEB 선택과 `p0_aeb_trial.launch.py`에 연결했다. 기존 기본 YAML 0.01은 이전 결과 재현용으로 보존한다. 실행 중 실제 AEB 파라미터는 0.05가 된다. 별도 프로필 없이 기존 legacy launch를 실행하면 기존 0.01 설정이 유지되므로 새 위임 launch를 사용해야 한다.

직선·평지 CARLA 평가용 변경이다. max_tilt=0.02, TTC·제동 파라미터, 속도 정규화, 메시지, 입력 누락/latch 규칙은 유지한다. 0.05를 넘는 값은 이전처럼 거부한다. 연속 N틱 확인·입력 누락 규칙 변경은 발표 뒤 검토로 남긴다.

## 검사

`check_aeb_yaw_profile_ros.py`가 실제 AEB·P0 Supervisor·Health·Zone 네 노드에 합성 입력을 전달한다.

1. 기존 0.01 설정에서 보고된 −0.014/기울기 −0.0017의 요청 누락과 latch 재현.
2. 새 설정에서 같은 순간값의 요청·정상 목표·다음 tick 진행과 원본/header 보존.
3. +0.014와 양쪽 정확한 ±0.05 경계 응답.
4. 해당 yaw에서 확인된 TTC 긴급 제동 전달.
5. 양의 한계 바로 밖 거부.
6. 음의 한계 바로 밖 거부.
7. 기울기 한계 유지.
8. NaN yaw 거부.
9. 다른 파라미터 보존과 실행 중 설정 변경 거부.

[클라우드 검증 기록](results/aeb_yaw_profile_cloud_verified_2026-11-09.json): 9개 yaw 회귀·전체 48개와 launch 구성 5개, 설치기 7+6개 및 중단 조건 검사를 통과했다. 실제 CARLA 재시험은 별도다.

표시는 **AEB_YAW_PROFILE_CHECK_PASS**, 사례 수는 9개다. `run_research_priority_checks.sh`는 기존 AEB 13개 뒤에 이 9개를 추가하고 양보 14·범위 8·후속 ROS 4개를 이어 확인한다(총 48개). 현재 노트북의 별도 폴더 준비기도 이 검사를 포함한다. [별도 폴더 안내](isolated_integration_notes.md).

## 실제 같은 조건 재시험

현재 사용자 노트북은 48개 합성 검사 PASS를 받았고 CARLA 설치 여부가 불확실하다. [환경 정보 수집](aeb_runtime_context_notes.md) 뒤 설치·전체 노드 환경이 준비되면 아래 시험 카드로 진행한다.

이미 control 제공자와 전체 노드가 구성된 작업본에서 새 배포의 `install_presentation_trials.sh`를 실행하고 사전검사를 통과한 뒤 기존 전체 명령을 재사용한다. 현재 노트북 D44 작업본에 이 설치기를 강제 적용하지 않는다.

보고에서 확인된 조건은 다음과 같다. 기존 controller/half 등 나머지 인자는 그대로 유지한다.

```bash
bash scripts/run_presentation_trial.sh mode:=carla method:=aeb p0_trial:=true conf:=0.7 \
  scenario:="$PWD/scenarios/s2_parked_crossing_d4.5m.yaml" \
  realtime:=true realtime_rate:=0.1
```

동작 중 `ros2 param get /aeb_baseline max_yaw_rate`가 0.05, max_tilt가 0.02인지 확인한다. 동일 tick의 ego yaw_rate/pitch, aeb_status, speed_requests, target_speed, mode/latch와 차량 이동·아이 앞 정지를 CSV/영상으로 남긴다. 실제 재시험 결과 수신 전에는 출발 문제가 현장에서 해결됐다고 기록하지 않는다.
