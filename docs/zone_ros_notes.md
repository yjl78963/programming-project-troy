# D4-2 ZoneManager 제한속도 ROS 연결

사용자 노트북에서 기존 코어 80개 통과를 확인한 다음 단계다.
이번 구현은 ZoneManager의 제한속도 요청 부분이며 가림 계산은 다음 단계다.

## 입출력과 설정

- 입력 /map/zones: pp_msgs/ZoneMap, reliable + transient_local, depth=1.
- 입력 /ego/state: pp_msgs/EgoState, reliable, depth=20.
- 출력 /planning/speed_requests: pp_msgs/SpeedRequest, source=zone.
- 출력 header와 tick은 계산 기준 EgoState에서 복사한다.
- 지도는 정적 입력이므로 map.tick과 ego.tick이 같을 필요는 없다.
- 지도·자차의 frame_id는 map이며 지도 시각은 자차 시각보다 미래일 수 없다.
- route_s와 구간 경계·여유 거리는 m, 제한속도는 m/s, decel은 m/s²다.
- 설정: src/pp_bringup/config/zone_manager.yaml.
- 12m/s, 2m/s², 2m, 응답 마감 0.8초는 개발용 설정이다.
- reply_timeout은 Supervisor의 0.8초 응답 예산 이하로 맞춘다.
- 설정 변경은 노드 재시작으로 적용한다.

## 누락과 세션

지도 미수신·잘못된 지도·위치·좌표계·미래 지도 시각에서는 zone 요청을 보류한다.
기존 Supervisor가 같은 틱의 zone 누락을 감지해 실제 시간 0.8초에 최대 제동한다.
마감 전 지도가 도착하면 대기 중인 최신 자차 틱을 처리한다.
중복 자차는 최초 수신 시각을 갱신하지 않으며 마감 후 정상 요청을 발행하지 않는다.
정상 요청은 자차 틱당 1회다. 정적 지도 변경은 다음 틱부터 적용한다.
틱/시각 역행 시 지도를 비우며 새 지도를 다시 발행해야 한다.
새 CARLA/bag 세션은 관련 노드도 함께 재시작하고 지도를 새로 받는 방식으로 운용한다.
이 구현은 합의된 락스텝 진행을 대상으로 한다.

## 검사와 구현 범위

scripts/check_zone_ros.py가 이전 check_health_ros.py의 통신 도구를 재사용한다.
실제 ZoneManager·HealthMonitor·Supervisor와 합성 지도·센서·Risk 요청을 연결한다.
YAML은 실제 ROS 파라미터 인자로 읽는다. 테스트는 격리된 ROS_DOMAIN_ID=81에서 실행한다.
9개 모두 통과하면 ZONE_ROS_CHECK_PASS, 결과 폴더에 summary.json을 남긴다.
의도적인 누락·오류 검사 중 WARN은 예상 출력이다.

/planning/zone_info와 occlusions는 가림 계산 완료 후 연결한다.
따라서 이번 단계는 스쿨존 제한속도를 적용하지만 SCHOOL_ZONE 표시 모드 전환은
아직 연결하지 않았다. ZoneInfo의 다음 경계 거리 변환도 그때 명시한다.
실제 Risk 구현, 횡단보도 정지 판단, 실제 차량 감속 성능은 이번 검사 범위 밖이다.
