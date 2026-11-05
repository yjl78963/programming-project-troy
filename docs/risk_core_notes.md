# D5-1 RiskEvaluator 가림 정지 상한 코어

노트북에서 D4-4 ZoneInfo ROS 검사 13개 통과를 확인한 다음 단계다.
이번 구현은 RiskEvaluator의 가림 정지 성분이다. ROS 노드·메시지는 추가하지 않는다.

## 입력과 단위

입력 ego_s는 차량 중심의 경로 거리 m, ego_speed와 speed_limit은 m/s다.
Candidate는 기존 지도 가림 후보이며 s_start/s_end/lateral_gap은 m다.
front_offset/rear_offset은 차량 중심부터 앞/뒤 끝까지 거리 m다.
a_brake는 양수 감속도 크기 m/s², reaction_time은 s,
stop_margin/pass_margin은 m, pedestrian_speed는 가정 보행 속도 m/s다.
모든 정책 값은 호출자가 명시한다. 아래 값은 단위 검사용이며 실측 설정이 아니다.

| 항목 | 검사용 값 |
|---|---:|
| a_brake | 4m/s² |
| reaction_time | 1s |
| stop_margin | 2m |
| front_offset / rear_offset | 각각 2m |
| pedestrian_speed | 2m/s |
| pass_margin | 1m |

## 정지 가능 속도

사용 거리 D = 가림 끝 - ego_s - front_offset - stop_margin.
진행 통로 겹침(gap=0) 후보는 가림 끝 대신 장애물 구간 시작 전에 정지하도록 계산한다.
정지 조건은 v*reaction_time + v²/(2*a_brake) <= D다.
반응시간과 제동거리를 모두 포함한 속도 상한을 계산하고 제한속도와 최솟값을 취한다.
후보가 여러 개면 모든 후보의 정지 상한을 만족해야 한다.
현재 속도가 모델 정지 상한을 넘으면 v_allowed=0, emergency=true로 표시한다.
이미 정지한 상태에서는 0을 유지한다. 이 판정은 실제 충돌 회피 성공의 증거가 아니다.

valid는 계산 입력의 유효성이다. valid=true가 현재 속도의 안전을 뜻하지 않는다.
occlusions=None은 미수신/불명이며 invalid다. 수신한 빈 배열과 구분한다.
후보가 없다는 결과는 NO_OCCLUSION_RESTRICTION이며 전역 RiskState.FREE가 아니다.
보행자·횡단보도 판단을 합치기 전에는 이 결과만으로 정상 주행을 확정하지 않는다.
cleared=true는 생산자가 실제 관측으로 확인했다는 계약으로만 받아들인다.
critical_obstacle_id는 지도 장애물 ID다. RiskState.critical_track_id(추적 객체 ID)에 복사하지 않는다.

## 선통과 설계 항목

현재 속도 일정 가정의 진단: (s_end - ego_s + rear_offset + pass_margin)/ego_speed
< lateral_gap/pedestrian_speed. 등호는 선통과로 인정하지 않는다.
pass_first_now는 진단값이며 실제 속도 상한 선택에 사용하지 않는다.
예: 정지 가능 속도 <=4m/s, 선통과 속도 >6.5m/s이면 8m/s 선통과를 골라도
Supervisor가 다른 요청 때문에 6m/s로 낮추면 두 조건 모두 성립하지 않는다.
추가 설계/팀 확인 항목: 선통과 속도 하한을 최종 속도 조정에서 보장하거나 재검증하는 방식.
이번 코어는 낮은 속도로 조정해도 정지 조건이 유지되는 정지 상한을 사용한다.

## 다음 연결 전 필요한 작업

가시 보행자 양보 판단과 입력 부족 처리를 구현한 뒤 전체 Risk 결과를 합친다.
ROS에서는 같은 tick의 입력을 결합하고 무효 결과를 정상 FREE로 발행하지 않아야 한다.
가림 생산자는 차량 중심 통과 후에도 후미+여유가 통과할 때까지 후보를 유지하도록
보완해야 한다. 현재 ZoneInfo 생산자의 후보 필터는 중심 위치 기준이므로
이번 코어의 후미 유지 규칙을 아직 ROS 입력에 연결한 상태는 아니다.
지도 후보의 끝은 실제 출현 위치를 확인한 값이 아니므로 출현 여유·치수·제동·지연을 검증한다.
이번 단계는 실제 Risk ROS 발행, 가시성 해제, 보행자 양보, CARLA 제동 검증을 완료한 상태가 아니다.

## 실행

bash scripts/check_risk_core.sh: 기존 100개와 새 20개, 총 120개 검사.
성공 표시 RISK_CORE_CHECK_PASS. 로그 ~/pp_notes/day5/risk_core.*.log.
