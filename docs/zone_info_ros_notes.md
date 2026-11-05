# D4-4 지도 가림 후보와 ZoneInfo ROS 연결

노트북에서 D4-3 코어 검사 100개 통과를 확인한 다음 단계다.
새 ROS 메시지 없이 기존 ZoneInfo.occlusions를 사용한다.

## 입출력과 시간

입력 /map/zones(ZoneMap), /map/route(nav_msgs/Path),
/map/static_obstacles(ObstacleArray)는 reliable + transient_local이다.
입력 /ego/state(EgoState), 출력 /planning/zone_info(ZoneInfo),
/planning/speed_requests(SpeedRequest, source=zone)는 reliable이다.
출력 header/tick은 기준 EgoState에서 복사한다. 정적 지도 tick은 자차와 달라도 된다.
지도는 map 좌표계이며 자차보다 미래 시각일 수 없다. 경로 pose의 빈 frame은 외부 map을 따른다.
네 입력이 모두 유효할 때만 info와 zone 요청을 발행한다.
미수신·유효하지 않은 지도는 정상 빈 가림 배열로 발행하지 않는다.
Supervisor의 실제 시간 응답 마감(현재 0.8초)에 누락 정지를 연결한다.
계산이 오래 걸리면 발행 직전에 마감을 다시 확인한다.
중복 ego는 마감을 갱신하지 않는다. 세션 역행 시 세 지도 모두 다시 받아야 한다.

## 형상과 보수적 처리

Obstacle.pose는 3D 박스 중심이고 size는 전체 길이/폭/높이(m)다.
정규화된 quaternion을 확인하고 평면 yaw 박스 또는 3D 회전 박스의 XY 포함 경계 상자를 만든다.
이는 카메라 시야 그림자 모델이 아닌 2D 가림 후보 계산이다. cleared는 항상 false다.
진행 통로 겹침 후보가 있으면 zone에서 0m/s, emergency=false 정지를 요청한다.
실제 충돌 확정이나 최적 정지 위치 계산은 아니다.
YAML의 ego_half_width=1m, margin=0m는 검사용 값이며 차량 실측 치수가 아니다.
occluder_source=map만 지원한다. perception을 지정하면 명시적으로 실패한다.

## 거리와 모드 표시의 개발 규칙

다음 구간은 구간 종류/제한속도가 바뀌는 다음 경계이며 진입·이탈을 포함한다.
경계가 없으면 dist_to_next_zone=+inf, next_speed_limit=현재 제한속도로 표현한다.
summary.json에서는 해당 무한 거리를 null로 기록해 표준 JSON을 유지한다.
이 거리 표현을 추가 팀 합의가 완료된 내용으로 기록하지 않는다.
ZoneInfo가 속도 요청보다 늦게 와도 Supervisor는 현재 틱의 표시 모드만 갱신한다.
이때 목표 속도를 재발행하거나 MRM/MRC 정지 상태를 해제하지 않는다.

## 실행과 검증 범위

scripts/check_zone_info_ros.py가 이전 시험 도구를 재사용해 13개 합성 ROS 검사를 실행한다.
실제 ZoneInfoManager·HealthMonitor·Supervisor, 합성 지도·센서·Risk 요청을 사용한다.
성공 표시 ZONE_INFO_ROS_CHECK_PASS, 로그/summary.json 기본 위치 ~/pp_notes/day4.
회귀 검사: 기존 코어 100개, 제한속도 ROS 9개, Supervisor ROS 7개.
ROS_DOMAIN_ID=81, ROS_LOCALHOST_ONLY=1에서 자동 검사한다. WARN은 고장 주입 중 예상 출력이다.
이번 단계는 실제 Risk 판단·보행자 출현 위치·CARLA 차량 제동·가시성 검증을 완료한 상태가 아니다.
