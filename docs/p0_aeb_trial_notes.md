# D51 AEB·P0 연결 검사와 팀 통합 인계

**사용자 노트북 확인 완료:** 업로드 summary/HTML에서 13/13 PASS, method=aeb, 소스 16개와 검토된 Supervisor 주석 변형, HTML의 정확한 일치를 확인했다. −0.0001·−0.05·−0.0 → +0.0 진단, 3틱 준비 뒤 다음 tick 정상 출력과 TTC 긴급 요청 전달을 확인했다. [사용자 확인 기록](results/day51_p0_aeb_user_report.json). 다음 작업은 연구실 통합 PC의 사전검사와 실제 기준 A 회귀다. 노트북의 동일 검사는 반복하지 않아도 된다.

사용자가 전달한 최신 요청은 연구실의 기존 전체 폐루프에서 **기준 A(method=aeb)의 미세 음수 속도 문제를 11/10 오전 전 수정**하는 것이다. 기존 C3+P0 제안 방식은 S2·S5·S6 아이 앞 정지가 된다는 보고가 있다. [연구실용 최소 수정 3개 인계](presentation_fixes_handoff.md)를 우선한다. 이 문서는 pp_integration이 없는 노트북에서도 실행할 수 있는 AEB·P0 합성 검사다.

## 현재 완성 범위와 일정

기존 AEB 코어와 ROS 노드는 구현돼 있었다. D9 노트북 코어 25개와 저장 결과 확인 화면의 ROS 18개 PASS 기록이 있으며, 과거 노트북 raw ROS summary를 직접 검토한 기록은 아니다. 이번 작업에서 기존 코어 25개와 ROS 18개를 새로 실행해 통과했다.

이번 검증본은 `SpeedToleranceAeb`와 P0 시작 Supervisor, 실제 Health·Zone을 연결하는 opt-in 코드/launch다. 13개 연결 검사와 실제 launch 네 프로세스에서 준비 3틱·다음 tick 출발·TTC 긴급 요청 전달을 확인했다. **비교용 코드와 합성 ROS 연결 검증본은 지금 팀 통합에 전달할 수 있다.** 노트북의 동일 검사는 아래 D51이다.

기존 연구실 전체 폐루프 성공은 사용자 전달 보고다. 이번 수정 적용 후의 실제 C3/Fusion ObjectArray·CARLA 제동 회귀·정지 거리·시연 성공은 이 클라우드 검사로 확인하지 않았다. 해당 실행 전까지 실제 제동 완료 시각을 확정하지 않는다. 기존 11/10~11/11 연구실 폐루프 일정의 검증 항목으로 남긴다. 임계값·차체 형상·등속 평면 모델은 시험용 설정이므로 실제 성능 보장으로 쓰지 않는다.

## 노트북에서 다음 실행

새 검증 커밋의 추가 파일을 설치한 뒤 실행한다. ROS Humble과 기존 install overlay, detector_cpu Python을 사용하며 재빌드·메시지 변경은 없다. AEB 부모 코드/코어/YAML은 별도 해시 사전검사로 확인하고 변경이 있으면 노드를 시작하기 전에 중단한다.

```bash
cd ~/programming-project-troy
bash scripts/run_p0_aeb_trial.sh
```

다른 테스트 노드가 없는 domain 89/localhost에서 실행한다. 검사기가 네 노드를 직접 시작·정리하므로 별도 launch나 source bag player를 함께 실행하지 않는다. 결과는 `~/pp_notes/day51/p0_aeb_*/index.html`, `summary.json`, 셸 LOG_FILE이다. 통과는 **`P0_AEB_INTEGRATION_CHECK_PASS`**, status=passed, case_count=13, method=aeb다.

## 동작과 13개 사례

1. 실제 네 노드의 3틱 입력 준비·다음 tick 정상 출력.
2. −0.05 ≤ ego.speed < 0와 부호가 음수인 0을 AEB 내부 사본에서 +0으로 보정, 원본 보존·중복 억제·원값 진단.
3. 확인된 TTC 위험의 요청이 실제 Supervisor까지 도달.
4. 시작 단계에서 확인된 긴급 요청을 대기 상태로 가리지 않음.
5. Objects 미수신 뒤 MRM latch와 입력 복구만으로 재출발하지 않음.
6. 같은 tick이라도 잘못된 header이면 정상 빈 장면으로 취급하지 않음.
7. 실제 역주행은 계속 거부.
8. NaN은 계속 거부.
9. 첫 관측 age 부족/속도 미확정은 0속도로 확정하지 않음.
10. 확인된 긴급 보행자를 다른 불확실 객체가 가리지 않음.
11. estop 우선 처리.
12. 실제 Health의 카메라 6틱 손실 정지.
13. 명시적 velocity_unknown가 있는 객체의 미확정 보존과 정책 변경 거부.

13번의 품질 플래그 분기는 Python proxy로 확인한다. 현재 노트북의 legacy Object에는 그 필드가 없으며, 새 DDS 스키마로 송수신한 검사가 아니다. 생산자와 소비자의 스키마 전환은 별도 공동 작업이다. `velocity_unknown` 필드를 추가하거나 메시지 소스를 바꾸지 않는다. 기존 Object의 age/point/confidence 및 현재 관측 객체 발행 계약은 유지한다. 부분 실패 프레임을 정상 빈 장면으로 제공할 수 없다.

## 팀 통합 시 사용할 모듈

다음 launch는 **입력 제공자가 있는 별도 통합 환경용**이며 D51 검사와 동시에 실행하지 않는다. detector/Fusion/bridge/player는 포함하지 않는다.

```bash
ros2 launch src/pp_bringup/launch/p0_aeb_trial.launch.py \
  repository:="$PWD" python_executable:="$HOME/pp_venvs/detector_cpu/bin/python"
```

- Supervisor: `pp_planning.supervisor_startup_trial`, `method=aeb`, `supervisor.yaml`.
- AEB: `pp_safety.aeb_speed_trial`, `aeb_baseline.yaml`. `ego_speed_negative_tolerance=0.05`.
- Health: `pp_safety.health_node`; Zone: `pp_planning.zone_info_node`, `zone_manager.yaml`.
- 외부 입력: 단일 clock/Ego, 카메라·LiDAR, map zones/route/static_obstacles, **실제 Fusion의** `/perception/objects`. 같은 tick/stamp와 map header가 필요하다.
- 출력: `/planning/speed_requests`의 source=aeb_baseline, `/planning/aeb_status`, `/planning/aeb_ego_speed_normalization`, Supervisor의 `/control/target_speed`·`/system/mode`.

TTC 임계 1.5s, AEB 응답 기한 0.6s, Supervisor 기한 0.8s, 센서/자세/품질 제한은 원래 YAML을 따른다. 새 launch의 Supervisor/Health/Zone/AEB와 기존 integ.launch의 같은 노드가 중복되면 안 된다. 팀원의 launch에 모듈을 선택해 넣는 방법과 이 독립 launch 중 하나를 사용한다. 코드만 넣어 AEB를 켜고 Supervisor를 method=proposed로 남겨 두면 비교 모드의 AEB 요청을 소비하지 않는다.

D50 bag은 센서·검출까지이고 ObjectArray를 포함하지 않는다. 해당 bag 하나를 AEB에 곧바로 연결해 제동 성능을 검증할 수는 없다. 다음 녹화본 검증에는 Fusion 출력과 그 품질 계약이 필요하다. 팀원 통보 초안은 저장하며 댓글은 자동 발송하지 않는다.
