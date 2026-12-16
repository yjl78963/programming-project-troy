# D9-3 주행 평가 지표 계산 코어

## 출발 상태

사용자 노트북의 저장 보고서에서 AEB ROS 18/18 및 AEB_ROS_RECORDED_PASS 확인.
이는 저장된 검사 기록 확인이며 새 ROS 실행 결과로 기록하지 않는다.
이번 작업은 평가 계산 코어다. ROS·CARLA·제어기를 실행하지 않으며 세 방식의 성능을 판정하지 않는다.

## 입력 계약 — 실제 자료 어댑터는 다음 단계

Sample: tick, stamp_ns(주행 시계 ns), speed_mps, accel_mps2,
front_clearance_m(차량 전면~보행자 외곽의 부호 있는 거리 m), processing_ns(호스트 단조 시계로 잰 틱 처리 기간 ns).
차량 중심~보행자 중심 거리나 Object.distance를 정지 여유로 대신 넣지 않는다.
두 시계의 절대값을 빼지 않는다. processing_ns는 시작~종료를 같은 단조 시계에서 뺀 기간이다.

Run: 고유 run_id, method(proposed/aeb/fixed_slow), scenario_id, condition_id, seed,
origin(synthetic/carla/physical), start_gate, finish_gate, samples, completed,
collisions, collision_log_complete. 조건 ID는 지도·경로·센서·물리·날씨·시드·트리거 규칙과 공통 버전을 대표해야 한다.
ID 일치만으로 실제 조건 일치를 입증하지 않으며 설정 원본과 출처 검증이 추가로 필요하다.
각 방식은 자기 제어 출력이 차량 운동에 반영된 별도 폐루프 실행 기록이 필요하다.
하나의 ego 궤적에서 목표속도 요청만 바꾼 재생은 폐루프 성능 비교가 아니다.

입력은 start_gate의 시작 시각부터 종료 시각까지 자른 하나의 실행 기록이다.
completed=true는 마지막 샘플이 finish_gate 도착 시각임을 제공자가 확인한 경우에만 지정한다.
중간 종료·충돌 후 중단 등을 도착 완료로 표시하지 않는다. 경계 도착 판정/시각 보간은 아직 구현하지 않았다.
샘플은 최소 2개이며 tick은 연속, stamp는 엄격히 증가해야 한다. 큰 샘플 간격은 오류로 처리한다.
기본 max_sample_gap_s=0.25는 잠정값이다. 검사 예제는 손계산을 위해 명시적으로 1.0s를 사용한다.

## 지표 정의

정지 임계값·hold·p95 계산법은 이번 코어의 제안 정의이며 최종 실험 기준은 팀과 확정해야 한다.

| 지표 | 계산 및 미확인 처리 |
|---|---|
| recorded_duration_s | 마지막 stamp - 첫 stamp |
| traversal_time_s | completed=true일 때만 기록 길이. 미도착은 null |
| collision_event_count | 전체 기록 구간의 충돌 로그가 완전하다고 선언된 경우 고유 이벤트 수. 그 외 null |
| collision_observed | 이벤트가 있으면 true, 완전한 빈 로그면 false, 나머지는 null |
| sampled_stop_clearance_m | speed<=0.1m/s가 0.5s 이상 이어진 정지 구간들에서 최소 여유. 최소 2샘플 필요. 해당 구간 여유 하나라도 누락이면 null |
| sampled_max_decel_mps2 | 기록 전체의 max(0,-accel). 계획 감속과 비상 감속을 분리한 값은 아님 |
| sampled_max_abs_jerk_mps3 | 인접 accel 차이 / stamp 차이의 절댓값 최댓값 |
| processing_mean_ms | 모든 틱의 processing_ns가 있을 때만 평균. 하나라도 없으면 null |
| processing_p95_ms | 오름차순 ceil(0.95*N)번째 값. 누락이 있으면 null |
| traversal_increase_vs_aeb_pct | (자기 통과시간/AEB 통과시간-1)*100. 자기/AEB 미도착이면 null |

Collision에는 고유 event_id와 stamp_ns가 필요하다. 중복 ID/기록 구간 밖 이벤트를 거부한다.
충돌 이벤트 레코드 수와 실제 접촉 에피소드 수는 같다고 가정하지 않는다.
현재 브리지는 같은 충돌 상대를 한 번만 보고하므로 이후 어댑터에서 그 의미도 기록해야 한다.
여유의 음수는 그대로 보존한다. 이를 충돌 센서 측정값으로 대신 쓰지 않는다.
정지 구간이 없거나 보행자 여유가 제공되지 않으면 null이며 임의로 0/2m를 채우지 않는다.
가속도·jerk·여유는 샘플에서 관측한 값으로, 샘플 사이 연속 운동의 극값을 보장하지 않는다.
비교 결과에는 폐루프 출처 미검증을 명시하고 자동 순위/목표 달성 판정을 내리지 않는다.

## 실행과 결과

저장소 루트에서 bash scripts/check_driving_metrics.sh. ROS source와 colcon build는 필요 없다.
결과: ~/pp_notes/day9/driving_metrics_<문자>/summary.json, metrics.csv와 상위 폴더의 검사 로그.
18개 검사와 DRIVING_METRICS_CORE_CHECK_PASS를 확인한다.
예제 AEB: 2초, 정지 여유 2m, 최대 감속 4m/s², 최대 jerk 8m/s³, 처리 평균 30ms/p95 50ms.
proposed +20%, fixed_slow +50%는 미리 만든 숫자의 산술 예제이며 실제 알고리즘 결과가 아니다.
JSON null은 CSV에서 빈 칸으로 저장한다. 실제 입력 파일/ROS bag 변환과 결과 표·그래프는 다음 작업이다.
관측→제동 명령, F1 반응 시간, 스쿨존 경계 속도, 반복 실험 통계는 아직 구현하지 않았다.
