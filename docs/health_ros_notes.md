# D3-5 HealthMonitor ROS 연결

## 파일과 입출력

- src/pp_safety/pp_safety/health_node.py: HealthMonitor ROS 노드.
- 실행 항목·의존성은 pp_safety/setup.py·package.xml에 반영되어 있다. 이전 register_health.py는 로컬 이전 도구로 제외한다.
- scripts/check_health_ros.py: 합성 센서 + 실제 HealthMonitor/Supervisor ROS 통신 검사.
- 입력: /ego/state (pp_msgs/EgoState), /ego/camera/front/image_raw
  (sensor_msgs/Image), /ego/lidar/points (sensor_msgs/PointCloud2).
- 출력: /system/health (pp_msgs/SensorHealth).
- use_sim_time=true에서는 ROS 시간원으로 /clock을 사용한다.
- 센서 구독은 best effort여서 reliable/best effort 발행자 모두와 연결 가능하다.
- 출력 header와 tick은 기준 EgoState에서 복사한다.

## 판정과 시간

센서 header.stamp와 EgoState.header.stamp를 정확히 맞춰 센서의 tick을 찾는다.
현재 틱 이하의 최신 수신만 사용하고, 이미 처리한 과거 메시지나 중복 메시지는
최초 monotonic 수신 시각을 갱신하지 않는다. 캐시는 종류별 최대 64개다.
첫 ego 전에는 /system/health를 발행하지 않는다.
두 센서가 오거나 join_wait가 지나면 틱당 기본 health를 1회 발행한다.
이후 센서/ego의 실제 시간 만료는 마지막 틱으로 추가 고장 이벤트를 발행한다.

기본 개발값: missing_limit=6, delay_limit=0.3초,
sensor_timeout=1.0초, ego_timeout=1.0초, join_wait=0.05초.
6틱 외 시간 한계는 잠정값이다. 설정 변경은 노드 재시작으로 적용한다.
join_wait는 Supervisor 0.8초 전체 응답 예산의 일부를 소비한다.
delay는 ROS 시각끼리의 차이이며 실제 시간 성능 지표는 아니다.
센서 콜백보다 /clock 콜백이 늦으면 결합 시점의 ROS 시각으로 보수적으로 추정한다.
시계 미준비는 ego_state_ok=false, 로그 CLOCK_NOT_READY로 처리한다.
틱/시각 역행 시 캐시를 비운다. bag 반복·브리지 재시작 시 전체 판단 노드를
함께 재시작해 세션을 구분한다. 과거 세션과 완전히 동일한 헤더는 구별할 수 없다.

미수신·지연 미상에서는 ok=false다. 메시지 delay=0은 이 경우의 유한한 대체값이며
실제 지연 0을 측정했다는 의미가 아니다. ticks_since_last=0만으로 정상 판단하지 않는다.
빈 점군은 메시지 수신으로 본다. 영상/점군의 내용·보정값·검출 품질 검증은 별도다.

## 검사 범위

합성 영상과 빈 점군, 20Hz 간격의 가상 stamp, 합성 zone/risk 요청을 사용한다.
메시지는 빠르게 진행하므로 20Hz 실시간 성능 검사나 CARLA 실험이 아니다.
센서 누락 유예 중 합성 risk는 보수적인 0m/s 요청을 보낸다.
실제 Risk 노드도 입력 부족을 빈 검출/정상 주행으로 바꾸지 않고 매 틱 대응해야 한다.
고장 보고 후 risk가 없어도 Supervisor는 0m/s, emergency=false로 MRM에 들어간다.
센서 복구만으로 MRM/MRC를 해제하지 않고 정지 확인과 명시적 reset이 필요하다.
시계/ego 중단은 실제 시간 타이머로 감지해 emergency=true 정지를 확인한다.

ROS_DOMAIN_ID=81, ROS_LOCALHOST_ONLY=1인 격리 시험 도메인에서 실행한다.
검사 스크립트가 노드와 발행자를 모두 생성하므로 수동 노드를 추가 실행하지 않는다.
9개 모두 통과해야 HEALTH_ROS_CHECK_PASS를 출력한다.
고장 주입 중 WARN은 예상 출력이다. 최종 PASS/FAIL과 summary.json으로 판단한다.
실제 차량 감속·정지거리·센서 처리 성능·Fusion/Risk 구현은 아직 이 검사 범위 밖이다.
