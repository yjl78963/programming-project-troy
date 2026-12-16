# D3-4 HealthMonitor 판단 코어

구현: src/pp_safety/pp_safety/health_core.py.
검사: src/pp_safety/test/test_health_core.py.
이번 단계는 Python 내부 계산이며 새 ROS 메시지를 만들지 않는다.

## 수신 판정

- 기존 수신 이력이 있고 누락이 6틱 미만이면 시간 조건 내에서 유예한다.
- 6틱 이상 누락은 ok=false다. 20Hz에서 명목상 0.3초다.
- ok=true라도 모든 센서가 현재 틱에 도착했다는 의미는 아니다.
- current_tick은 내부 검사값이며 ROS에서는 ticks_since_last로 신선도를 구분한다.
- 처음부터 미수신인 센서는 ok=false, counter=0, delay=NaN이다.
- 위 counter=0은 정상 수신 증거가 아니라 마지막 수신 시점을 모른다는 표현이다.
- NaN은 코어 내부의 지연 미상 표시다. 이 결과를 ROS SensorHealth에 그대로 넣는 연결은 아직 구현하지 않았다.
- 지연 기준·실제 시간 만료·잘못된 틱/시간도 ok=false다.
- ego 하트비트는 별도로 판정하고 ego_state_ok에 반영한다.
- 센서 복구는 정상으로 보고한다. MRM/MRC 유지·해제는 Supervisor 책임이다.

## 시간과 파라미터

검사용 값: missing_limit=6, delay_limit=0.3s,
sensor_timeout=1.0s, ego_timeout=1.0s.
missing_limit 외 시간 한계는 이 단계의 검사용 값이며 실측 확정값이 아니다.
함수 입력 now/received_at/ego_received_at은 같은 monotonic 시계의 초 단위다.
delay는 같은 ROS 시계에서 계산한 수신 지연 초이며 monotonic과 stamp를 직접 빼지 않는다.
단위 검사는 가상 입력으로 수행한다. 실제 센서 고장 검출 시간 측정이 아니다.

## 다음 ROS 연결의 책임

- 영상·점군 stamp를 EgoState tick에 연결하고 현재 틱 이하의 최신 샘플을 제공.
- 미래/과거 세션을 섞지 않도록 캐시·세션 초기화 구현.
- 동일 메시지 재전송으로 최초 monotonic 수신 시각을 갱신하지 않음.
- 콜백 순서 때문에 처음부터 미수신으로 성급히 판정하지 않도록 짧은 결합 대기.
- ROS 시계 준비와 수신 지연 계산을 검증하고 실제 시간 감시는 steady timer 사용.
- health를 매 틱 발행하고 /clock·ego 중단도 별도 감시.

6틱 유예 중 risk 요청 자체가 끊기면 Supervisor는 프로그램 입력 누락으로 최대 제동한다.
Risk 노드는 센서/인지가 부족해도 매 틱 보수적인 요청을 내는 구조가 필요하다.
알 수 없는 인지를 정상 빈 객체로 만들지는 않는다.
ROS 연결 검사에서는 이 동작의 합성 요청을 사용하고 실제 Risk 구현은 별도로 검증한다.

현재는 HealthMonitor 노드·센서 수신·F1 폐루프 제동을 검증한 상태가 아니다.
노트북 검사 성공 후 D3-4 판단 코어 검증 완료로 기록한다.

## 실행과 기록

저장소 최상위에서 bash scripts/check_health_core.sh를 실행한다.
기존 Supervisor 40개와 새 HealthMonitor 20개가 모두 통과해야
HEALTH_CORE_CHECK_PASS가 출력된다. 로그 기본 위치는 ~/pp_notes/day3다.
