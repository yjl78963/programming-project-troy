# D4-1 ZoneManager 제한속도 코어

## 현재 단계

사용자 노트북에서 HealthMonitor–Supervisor 합성 ROS 검사 9개 통과를 확인했다.
이번에는 ZoneManager의 경로 구간별 제한속도 계산과 단위 검사를 추가한다.
새 ROS 노드·메시지·토픽·실행 항목은 아직 추가하지 않는다.

## 입력과 결과

- route_s, s_start, s_end, buffer_distance: 경로를 따라 잰 거리 m.
- speed_limit, default_limit, requested_speed: 속도 m/s.
- decel: 사용할 수 있다고 가정한 감속도 크기 m/s², 양수.
- route_s는 EgoState의 차량 중심 위치 기준이다. 전면 범퍼 기준 거리는 아니다.
- zones=None은 지도 미수신, 빈 배열은 수신한 지도에 특별 구간이 없다는 뜻이다.
- 지도 미수신/잘못된 지도/잘못된 위치에서는 valid=false다.
- 무효 결과의 zone_type=None과 requested_speed=0은 내부 표시다.
  이를 일반도로 정상 ZoneInfo나 정상 zone 요청으로 발행하지 않는다.
- ROS 연결 단계에서는 무효 입력 때 zone 요청을 제공하지 않고
  기존 Supervisor의 응답 마감 정지 경로와 연결해 검증한다.

## 이번 구현의 개발 규칙

구간은 [시작, 끝)이다. 겹친 구간은 가장 낮은 제한속도를 사용한다.
겹침의 구간 종류 표시는 SCHOOL_ZONE, RESIDENTIAL, GENERAL 순서다.
다음 구간 거리는 유효한 구간 종류 또는 제한속도가 바뀌는 다음 경계까지다.
진입과 이탈을 모두 포함하고 변화 없는 경계는 건너뛴다.
미래 경계가 없으면 거리는 None이다. 위 값들은 Python 내부 결과이며
ROS ZoneInfo 필드로 변환하는 규칙은 다음 ROS 연결 단계에서 명시한다.
이 개발 규칙들을 추가 팀 합의가 완료된 사항으로 기록하지 않는다.

진입 전 속도 상한 = sqrt(진입 제한속도² + 2 × decel × 사용 가능한 거리).
사용 가능한 거리 = max(0, 경계까지 거리 - buffer_distance).
현재 제한속도와 모든 미래 경계의 속도 상한 중 최솟값을 요청한다.
검사용 default_limit=12m/s, decel=2m/s², buffer_distance=2m는 실측 확정값이 아니다.
실제 감속 능력, 제어 지연, 경사, 차량 전면 위치는 CARLA 통합 때 검증해야 한다.

## 범위와 실행

bash scripts/check_zone_core.sh로 기존 60개와 새 20개, 총 80개를 검사한다.
성공 표시: ZONE_CORE_CHECK_PASS. 로그: ~/pp_notes/day4/zone_core.*.log.
20개는 경계·겹침·진입 전 속도·미수신과 빈 지도·오류·Supervisor 계산 호환성 검사다.
ROS 토픽 연결이나 실제 차량 감속 검사는 아니다.
주정차 가림·보행자·횡단보도 일시정지·AEB·추적 기능은 아직 구현하지 않았다.
