# 인터페이스 합의서 (ROS 2 토픽·메시지)

2026-11-02 · 김재원

> **이 파일이 합의서 원본이에요 (11/4부터).** 수정은 이 파일을 고쳐 PR 또는 main 커밋으로 올리고, 커밋 메시지에 바뀐 내용을 적어요. 상대가 확인하면 확정이에요. 예전 Claude 문서는 보관용이에요.

김재원과 이용재가 따로 개발한 노드가 그대로 연결되도록, 토픽 이름·메시지
형식·좌표계·단위·시간 기준을 여기서 고정해요. 확장 기능(앞차 추종, 신호
교차로, 양보, 다차로)에 필요한 자리도 미리 넣어 두었고, 표시한 "확장"
항목은 지금 당장 구현하지 않아도 돼요. 이 문서는 초안이라, 마지막 절의
열린 질문을 둘이 정한 뒤 확정해요.

## 1. 공통 규칙

| 항목          | 규칙                                                                                                                                                              |
|---------------|-------------------------------------------------------------------------------------------------------------------------------------------------------------------|
| 환경          | Ubuntu 22.04, ROS 2 Humble, CARLA 0.9.15 (동기 모드, Δt = 0.05 s)                                                                                                 |
| 시간          | 모든 노드 `use_sim_time: true`. 브리지가 틱마다 `/clock` 발행. `header.stamp` = 그 데이터가 나온 틱의 시뮬레이션 시간                                             |
| 틱 번호       | 우리 메시지에는 `tick`(uint64, CARLA frame 번호)을 넣어 지연을 틱 단위로 재요                                                                                     |
| 단위          | SI만 사용: m, s, m/s, m/s², rad. km/h는 화면 표시에서만 변환                                                                                                      |
| 좌표계        | ROS 표준(REP-103): x 앞, y 왼쪽, z 위, 오른손 좌표계. CARLA는 왼손 좌표계(y 오른쪽)라서 **변환은 브리지에서만** 하고, 다른 노드는 CARLA 좌표를 직접 다루지 않아요 |
| 각도          | yaw는 라디안, −π~π, 반시계 방향이 +                                                                                                                               |
| 이름          | 토픽은 `/<영역>/<대상>` 소문자+밑줄. 영역: `ego`, `map`, `perception`, `planning`, `control`, `system`, `sim`                                                     |
| QoS           | 센서·주기 토픽: reliable, keep last 5. 한 번만 보내는 지도·경로·구역 정보: reliable + transient_local (나중에 켜진 노드도 받을 수 있게)                           |
| 메시지 패키지 | 우리 메시지는 모두 `pp_msgs` 하나에 둡니다. 수정은 둘이 합의한 뒤에만                                                                                             |
| 정답(GT)      | 시뮬레이터 정답은 `/sim/gt/...` 토픽에만 있고, **평가 노드 외에는 구독 금지**                                                                                     |

**틱 진행 방식 (결정, 11/2):** 락스텝. 브리지는 매 틱 센서를 발행한 뒤
그 틱의 `/control/target_speed`를 받을 때까지 기다렸다가 다음 틱을
진행해요.

- **타임아웃:** 실제 시간 1초 안에 명령이 없으면 최대 제동 + 경고 로그
  (발생하면 버그로 보고 원인 확인)

- **Supervisor는 매 틱 반드시 발행:** 카메라가 끊기는 F1에서도 멈추지
  않도록 카메라가 아니라 `/clock`(또는 `/ego/state`) 기준으로 발행

- **지연 파라미터:** 명령을 k틱 늦게 적용하는 `command_delay_ticks`(기본
  0)를 두어 반응 지연을 실험 조건으로 바꿀 수 있게 함

- **실제 처리 시간은 따로 측정:** 노드별 처리 시간(목표: 틱당 인지+판단
  ≤ 50 ms)을 로그로 남김

- **데모용 자유 진행:** `wait_for_command: false` 설정으로 기다리지 않고
  돌릴 수 있게 함 (실험에는 사용하지 않음)

**평가 원칙 (결정, 11/2):** 제안 방식은 항상 baseline과 같은
조건·시드에서 비교해요. 확장 기능도 단순한 비교 대상을 하나씩 둡니다(예:
앞차 추종은 고정 차간 거리 방식).

**판단 규칙 (결정, 11/4):** 판단 노드는 도로교통법 제27조를 따라요. ①
스쿨존 신호 없는 횡단보도: 보행자가 없어도 정지선 앞에서 일시정지 후
출발(7항) ② 횡단보도 위·주변에서 건너는 중이거나 건너려는 보행자가
있으면 정지, 다 건너면 출발(1항) ③ 횡단보도가 없는 곳을 건너는
보행자에게도 정지(5항, S2 해당). "건너려는 중" 잠정 기준: 차도
가장자리에서 1.5 m 이내이면서 차로 쪽으로 0.3 m/s 이상 움직임(이용재가
구현하며 조정).

**Supervisor 입력 결합 (결정, 11/4):** 매 틱 `/ego/state`를 받으면 같은
`tick`의 `SpeedRequest`와 `SensorHealth`를 모아요(stamp가 아니라 `tick`
필드로 매칭).

- **비교 방식은 파라미터** **`method`로 선택, 방식별 필수 입력:**
  `proposed` = zone + risk + health / `aeb` = zone + aeb_baseline +
  health / `fixed_slow` = zone + health(고정 서행 속도는 파라미터)

- **채택:** 필수 입력이 다 오면 가장 낮은 `speed`, `emergency`는
  하나라도 true면 true. 필수 입력이 다 오기 전에는 정상 속도를 확정하지
  않음

- **마감:** ego 수신 후 실제 시간 0.8 s(개발용 잠정값, 전체 경로 공통
  예산). `/clock`이 멈춰도 동작하도록 steady clock으로 재고, 브리지
  락스텝 타임아웃(1 s)보다 짧게 유지. 노드별 처리 시간을 잰 뒤 조정

- **실패 처리 ① 누락·마감 초과**(노드 멈춤·버그): `speed=0`,
  `emergency=true`(최대 제동), `reason`에 빠진 입력 기록

- **실패 처리 ② health가 센서 고장 보고**(F1·F3): MRM. `speed=0`,
  `emergency=false`(제어기 감속 제한 안에서 정지), `/system/mode` = MRM
  → 실제 정지 확인 후 MRC. 고장 센서 때문에 risk 요청이 빠진 경우도 ①이
  아니라 ②로 처리(F1 실험이 급제동이 아니라 안전 정지로 나오게)

**긴급정지·복구·리셋 (결정, 11/4):**

- `/system/estop`=true: `emergency=true`(최대 제동), `/system/mode` =
  MRM(reason "estop") → 정지 확인 후 MRC. 센서 고장은 위 ②의 MRM

- estop=false나 센서 복구만으로는 다시 출발하지 않음

- 해제 조건: estop 해제 + 필수 입력 정상 + 실제 정지 상태에서
  `/system/reset`(std_msgs/Empty, 서비스 아님) 수신. 조건이 안 맞으면
  리셋 거부, 사유를 `/system/mode`의 `reason`과 로그에 기록

- 정지 판정 속도·유지 시간(`v_stop`, `t_hold`)은 파라미터, 시험 후 확정

**기존 합의 유지 확인 (11/4):** 위험 상태는 `/planning/risk`, 가림
결과는 `ZoneInfo.occlusions`에 넣고 별도 OcclusionArray 메시지는 만들지
않음. 평가에서는 사전 정보 기반 가림 결과와 센서 기반 결과를 구분해
기록.

### ROS 네트워크 설정 (제안, 11/5, 김재원, 이용재 확인 전)

ROS 2(DDS)는 같은 망의 모든 ROS 노드를 자동으로 찾아 연결한다. 연구실 망에서
다른 기기의 노드와 섞이면 정의가 다른 메시지를 받아 `sequence size exceeds
remaining buffer` 경고가 나고(11/5 확인), 녹화본에 남의 메시지가 들어갈 수 있다.

- **혼자 실험·녹화할 때:** `export ROS_LOCALHOST_ONLY=1` (PC 안에서만 통신).
  연구실 PC는 `~/.bashrc`에 넣어 둠.
- **두 기기를 연결할 때(통합·같이 디버깅):** 두 기기 모두
  `export ROS_LOCALHOST_ONLY=0` + `export ROS_DOMAIN_ID=42`. 연구실 다른
  사람들은 기본값 0을 쓰므로 섞이지 않음. 연결 확인은 한쪽에서
  `ros2 topic list`로 상대 토픽이 보이는지.
- 녹화본을 만들 때는 항상 `ROS_LOCALHOST_ONLY=1`(재현성).

## 2. 전체 구조

![노드 구성과 주요 데이터 흐름 · 색 = 담당](interface_structure.png)

*노드 구성과 주요 데이터 흐름 · 색 = 담당*

브리지가 내는 `/ego/*`(카메라·LiDAR·자차 상태), `/tf`, `/clock`은 모든
노드가 받고, `objects`는 risk_evaluator와 aeb_baseline이 같이 받아요.
zone_manager, risk_evaluator, aeb_baseline은 모두 같은 `speed_requests`
토픽으로 요청을 보내고, 평가(pp_eval)는 주행 뒤 rosbag을 읽어요.

## 3. 토픽 목록

주기가 "틱"인 토픽은 매 틱(20 Hz) 발행해요. 담당은 발행 노드를 만드는
사람이에요.

| 토픽                            | 메시지                                       | 발행 → 구독                             | 주기     | 담당        | 단계                                               |
|---------------------------------|----------------------------------------------|-----------------------------------------|----------|-------------|----------------------------------------------------|
| `/clock`                        | rosgraph_msgs/Clock                          | 브리지 → 전체                           | 틱       | 김재원      | 필수                                               |
| `/ego/camera/front/image_raw`   | sensor_msgs/Image (bgr8)                     | 브리지 → 검출, 화면                     | 틱       | 김재원      | 필수                                               |
| `/ego/camera/front/camera_info` | sensor_msgs/CameraInfo                       | 브리지 → 거리·추적                      | 틱       | 김재원      | 필수                                               |
| `/ego/lidar/points`             | sensor_msgs/PointCloud2 (x, y, z, intensity) | 브리지 → 거리·추적                      | 틱       | 김재원      | 필수                                               |
| `/ego/state`                    | pp_msgs/EgoState                             | 브리지 → 판단 전체                      | 틱       | 김재원      | 필수                                               |
| `/tf`, `/tf_static`             | tf2_msgs/TFMessage                           | 브리지 → 전체                           | 틱 / 1회 | 김재원      | 필수                                               |
| `/map/route`                    | nav_msgs/Path                                | 브리지 → 판단, 제어                     | 1회      | 김재원      | 필수                                               |
| `/map/zones`                    | pp_msgs/ZoneMap                              | 브리지 → ZoneManager                    | 1회      | 김재원      | 필수                                               |
| `/map/static_obstacles`         | pp_msgs/ObstacleArray                        | 브리지 → ZoneManager                    | 1회      | 김재원      | 필수 (주정차 차량 사전 정보, 실험 가정)            |
| `/perception/detections`        | pp_msgs/Detection2DArray                     | 검출 → 거리·추적                        | 틱       | 김재원      | 필수                                               |
| `/perception/objects`           | pp_msgs/ObjectArray                          | 거리·추적 → 판단, AEB                   | 틱       | 이용재      | 필수                                               |
| `/planning/zone_info`           | pp_msgs/ZoneInfo                             | ZoneManager → RiskEvaluator, Supervisor | 틱       | 이용재      | 필수                                               |
| `/planning/risk`                | pp_msgs/RiskState                            | RiskEvaluator → 화면, 평가              | 틱       | 이용재      | 필수                                               |
| `/planning/speed_requests`      | pp_msgs/SpeedRequest                         | 각 판단 노드, AEB → Supervisor          | 틱       | 발행하는 쪽 | 필수                                               |
| `/control/target_speed`         | pp_msgs/TargetSpeed                          | Supervisor → 제어기                     | 틱       | 이용재      | 필수                                               |
| `/control/cmd`                  | pp_msgs/ControlCmd                           | 제어기 → 기록·화면                      | 틱       | 김재원      | 필수                                               |
| `/system/health`                | pp_msgs/SensorHealth                         | HealthMonitor → Supervisor              | 틱       | 이용재      | 필수                                               |
| `/system/mode`                  | pp_msgs/DrivingMode                          | Supervisor → 화면, 평가, 브리지(비상등) | 틱       | 이용재      | 필수                                               |
| `/system/estop`                 | std_msgs/Bool                                | 화면·운영자 → Supervisor                | 이벤트   | 김재원      | 필수                                               |
| `/system/reset`                 | std_msgs/Empty                               | 운영자 → Supervisor (MRM 해제)          | 이벤트   | 김재원      | 필수                                               |
| `/sim/fault`                    | pp_msgs/FaultEvent                           | 브리지 → 평가                           | 이벤트   | 김재원      | 필수 (F1 주입 기록)                                |
| `/sim/events`                   | pp_msgs/SimEvent                             | 브리지 → 평가                           | 이벤트   | 김재원      | 결정(11/4): 보행자 출현 트리거·충돌·경로 종료 기록 |
| `/sim/gt/actors`                | pp_msgs/ActorArray                           | 브리지 → **평가만**                     | 틱       | 김재원      | 필수                                               |
| /sim/gt/segments                | pp_msgs/VisibleSegmentArray                  | 브리지 → 평가·자동 라벨링만             | 틱       | 김재원      | 확장                                               |
| `/perception/traffic_lights`    | pp_msgs/TrafficLightArray                    | 브리지(V2I 수신 가정) → 교차로 판단     | 틱       | 김재원      | 확장                                               |
| `/perception/lead_vehicle`      | pp_msgs/LeadVehicle                          | 거리·추적 → 앞차 추종                   | 틱       | 이용재      | 확장                                               |

- **속도 요청은 한 토픽에 모아요.** ZoneManager(구간 제한),
  RiskEvaluator(가림·보행자), AEB baseline, 확장 기능(앞차 추종, 신호)이
  각자 `SpeedRequest`를 내면, Supervisor가 가장 낮은 속도를 골라
  `/control/target_speed`로 보내요. 새 기능을 넣어도 토픽을 바꿀 필요가
  없어요.

- **baseline 실험:** RiskEvaluator를 끄고 AEB baseline을 켜서 돌려요. 두
  노드가 같은 요청 토픽을 쓰므로 launch 설정만 바꾸면 돼요.

- **제어기 위치:** LocalPlanner는 CARLA 차량 객체가 필요해서 브리지
  프로세스 안에서 돌리고, 실제 적용한 명령을 `/control/cmd`로 발행해
  기록해요.

## 4. 사용자 정의 메시지 (pp_msgs)

모든 메시지는 `std_msgs/Header header`와 `uint64 tick`으로
시작해요(아래에서는 생략, 배열 안에 들어가는 원소 메시지인
Zone·Obstacle·Detection2D·Object·Occlusion·SensorStatus·Actor·TrafficLight는
제외). "A.msg / B.msg"로 묶은 곳은 위 줄의 배열이 A, 나머지 필드가 원소
B예요. 위치·속도는 따로 적지 않으면 `map` 프레임 기준이에요. "확장"
필드는 지금은 기본값으로 채워도 돼요.

### 브리지·지도 (김재원)

    # EgoState.msg
    geometry_msgs/Pose pose          # map 프레임, base_link 위치
    float64 speed                    # m/s, 진행 방향 속도
    float64 accel                    # m/s^2, 진행 방향 (감속은 음수)
    float64 yaw_rate                 # rad/s
    float64 route_s                  # m, 경로 시작점부터 진행 거리
    int32 lane_index                 # 확장: 현재 차로 (오른쪽부터 0)
    int32 lane_count                 # 확장: 같은 방향 차로 수

    # ZoneMap.msg  (transient_local, 시나리오 시작 시 1회)
    Zone[] zones

    # Zone.msg
    uint8 GENERAL=0
    uint8 SCHOOL_ZONE=1
    uint8 RESIDENTIAL=2              # 확장
    uint8 type
    float64 s_start                  # m, 경로 위 구간 시작
    float64 s_end                    # m, 경로 위 구간 끝
    float64 speed_limit              # m/s

    # ObstacleArray.msg / Obstacle.msg  (주정차 차량 사전 정보)
    Obstacle[] obstacles
    uint32 id
    geometry_msgs/Pose pose          # 차량 중심
    geometry_msgs/Vector3 size       # m, 길이·폭·높이

    # ControlCmd.msg
    float64 throttle                 # 0~1
    float64 brake                    # 0~1
    float64 steer                    # -1~1
    bool hazard_lights

    # FaultEvent.msg
    string fault_id                  # "F1" 등
    string target                    # "camera_front"
    bool active                      # 주입 시작 true / 종료 false

결정(11/4): 평가에 필요한 시뮬레이터 사건을 로그가 아니라 녹화본에
남기기 위한 메시지예요. README 7절 "실제 출현 시각은 로그로 남긴다"와
충돌 지표용이에요.

    # SimEvent.msg  (브리지 → 평가, 이벤트, reliable keep last 50)
    string event                     # "scenario_start", "pedestrian_trigger", "collision", "route_finished"
    uint32 actor_id                  # 관련 액터 (보행자, 충돌 상대 등), 없으면 0
    float64 value                    # 사건별 값: 트리거 시 gap(m), 충돌 시 충격량(N·s)
    string detail                    # 사람이 읽는 한 줄 설명

결정(11/4): `Actor.msg`에 가시성 정답 필드 2개를 추가해요. 카메라와 같은
위치·해상도·화각의 인스턴스 분할 카메라로, 각 액터가 화면에 실제로
보이는 픽셀 수와 보이는 영역의 박스를 넣어요. 검출 재현율(README "시야
내 30 m 이내")과 자동 라벨링에 써요. 브리지 설정
`gt_visibility: true`(launch `gt:=true`)일 때만 채워지고, 꺼 두면
0이에요. **필드가 늘어서 11/3 이전 녹화본의** **`/sim/gt/actors`는 새
메시지로 읽을 수 없어서 다시 녹화해요.**

결정(11/4): 새 토픽 `/sim/gt/segments`(`VisibleSegmentArray`)를
추가해요. 인스턴스 분할 카메라에 보이는 물체 조각 하나마다
`semantic_tag`(12 보행자, 13 라이더, 14 승용차, 15 트럭, 16 버스, 18
오토바이, 19 자전거), `instance_id`, `actor_id`(3D 박스 투영으로 짝지은
액터, 맵에 원래 세워진 주차 차량처럼 액터가 없으면 0), `pixels`,
`bbox`(px)를 넣어요. 같은 매칭으로 `/sim/gt/actors`의
`visible_pixels`·`visible_bbox`가 보행자 여러 명과 차량에도
채워져요(전에는 보행자 1명일 때만). 기존 메시지는 바꾸지 않아서 이전
녹화본도 그대로 읽혀요. `gt:=true`일 때만 나오고, 평가와 자동 라벨링에만
써요.

결정(11/4): `/map/static_obstacles`의 `pose`를 가림 차량 3D 박스의
중심으로 바꿨어요(전에는 액터 원점 = 차 바닥 중심). 그래서 z가 차 높이의
절반만큼 올라가요. 크기(`size`)는 그대로예요.

    # Actor.msg 추가 필드 (기존 필드 뒤에)
    uint32 visible_pixels            # camera_front에 보이는 픽셀 수, 0 = 안 보임 또는 GT 카메라 꺼짐
    float32[4] visible_bbox          # px [x_min, y_min, x_max, y_max], 보이는 픽셀의 박스, 없으면 0

고장 주입(F1·F3)은 시나리오 YAML의 `faults`로
설정해요(`target: camera_front | lidar_top`, 시작은 경로 거리 `start_s`
또는 시간 `start_time`). 브리지는 그 센서 토픽 발행만 멈추고(CARLA
센서는 계속 돔), 시작·종료를 `/sim/fault`로 기록해요.

### 인지

    # Detection2DArray.msg / Detection2D.msg  (김재원: YOLO)
    Detection2D[] detections
    string class_name                # "person", 확장: "car", "bus", "truck", "bicycle", "sports ball"
    float32 score                    # 0~1
    float32 x_min                    # px, 영상 좌상단 원점
    float32 y_min
    float32 x_max
    float32 y_max

    # ObjectArray.msg / Object.msg  (이용재: 거리·추적)
    Object[] objects
    uint32 track_id
    string class_name
    geometry_msgs/Point position     # map 프레임, 물체 바닥 중심
    geometry_msgs/Vector3 velocity   # m/s, map 프레임
    float32 distance                 # m, base_link에서의 거리
    float32 confidence               # 0~1
    uint32 age                       # 추적된 틱 수
    uint32 num_points                # 거리 추정에 쓴 LiDAR 점 수 (적으면 불확실)

    # LeadVehicle.msg  (확장)
    bool valid
    uint32 track_id
    float64 gap                      # m, 앞차 뒷범퍼까지
    float64 relative_speed           # m/s, 가까워지면 음수

    # TrafficLightArray.msg / TrafficLight.msg  (확장, V2I 가정)
    TrafficLight[] lights
    uint8 RED=0
    uint8 YELLOW=1
    uint8 GREEN=2
    uint8 state
    float64 stop_line_s              # m, 경로 위 정지선 위치

### 판단·제어·시스템

    # ZoneInfo.msg  (이용재: ZoneManager)
    uint8 zone_type                  # Zone.type과 같은 값
    float64 speed_limit              # m/s, 현재 구간 제한
    float64 dist_to_next_zone        # m
    float64 next_speed_limit         # m/s
    Occlusion[] occlusions           # 전방 가림 구간

    # Occlusion.msg
    uint32 obstacle_id
    float64 s_start                  # m, 경로 위 가림 시작
    float64 s_end                    # m, 가림 끝 (보행자 출현 가정 지점)
    float64 lateral_gap              # m, 가림 끝에서 내 진행 통로까지 (w_lat)
    bool cleared                     # 가림 너머 시야 확보·비어 있음

    # RiskState.msg  (이용재: RiskEvaluator)
    uint8 FREE=0
    uint8 OCCLUSION_STOPPABLE=1
    uint8 OCCLUSION_PASS_FIRST=2
    uint8 PEDESTRIAN_YIELD=3
    uint8 decision
    float64 v_allowed                # m/s, 이 판단이 허용하는 최대 속도
    float64 min_ttc                  # s, 없으면 큰 값
    uint32 critical_track_id
    string reason                    # 로그·화면용 한 줄 설명

    # SpeedRequest.msg  (요청하는 모든 노드)
    string source                    # "zone", "risk", "aeb_baseline", 확장: "acc", "traffic_light"
    float64 speed                    # m/s, 허용 최대 속도 (0 = 정지)
    bool emergency                   # true면 최대 제동 허용
    string reason

    # TargetSpeed.msg  (이용재: Supervisor → 제어기)
    float64 speed                    # m/s
    bool emergency
    string source                    # 채택된 요청의 source

    # DrivingMode.msg
    uint8 NORMAL=0
    uint8 SCHOOL_ZONE=1
    uint8 MRM=2
    uint8 MRC=3                      # MRM 후 정지 완료
    uint8 DEGRADED=4                 # 확장
    uint8 mode
    string reason

    # SensorHealth.msg  (이용재: HealthMonitor)
    SensorStatus[] sensors
    bool ego_state_ok

    # SensorStatus.msg
    string name                      # "camera_front", "lidar_top"
    bool ok
    uint32 ticks_since_last          # 마지막 수신 후 지난 틱 (6 이상이면 고장)
    float64 delay                    # s, 수신 시각 − header.stamp

    # ActorArray.msg / Actor.msg  (정답, 평가 전용)
    Actor[] actors
    uint32 carla_id
    string type                      # "walker", "vehicle"
    geometry_msgs/Pose pose
    geometry_msgs/Vector3 velocity
    geometry_msgs/Vector3 size

## 5. 좌표 프레임 (tf)

프레임은 `map → base_link → 센서` 한 줄로 단순하게 둡니다. 자차 위치는
시뮬레이터 값을 쓰므로(위치 추정은 범위 밖) `odom` 프레임은 두지 않아요.

| 프레임                 | 의미                                                         | 발행          |
|------------------------|--------------------------------------------------------------|---------------|
| `map`                  | CARLA 월드를 ROS 좌표계로 바꾼 것 (y 부호, yaw 부호 반전)    | 기준          |
| `base_link`            | 자차 기준점. CARLA 차량 transform 위치(차량 중심, 바닥 높이) | `/tf`, 틱마다 |
| `camera_front`         | 카메라 장착 위치 (x 앞, y 왼쪽, z 위)                        | `/tf_static`  |
| `camera_front_optical` | 영상 계산용 (z 앞, x 오른쪽, y 아래). CameraInfo의 frame_id  | `/tf_static`  |
| `lidar_top`            | LiDAR 장착 위치                                              | `/tf_static`  |

- **CARLA → ROS 변환 (브리지 담당):** 위치 (x, y, z) → (x, −y, z), 회전
  yaw → −yaw, pitch → −pitch, roll은 그대로. CARLA 각도는 도(degree)라서
  라디안으로 바꿔요. LiDAR 점군도 같은 규칙으로 y 부호를 바꿔 발행해요.

- **카메라 내부 파라미터:** CARLA 카메라의 해상도와 FOV로 초점거리를
  계산해 CameraInfo에 넣어요(왜곡 없음). 초점거리 = 가로 해상도 ÷ (2 ×
  tan(FOV/2)).

- **센서 장착 값(위치·FOV·해상도)은 설정 파일 하나(`sensors.yaml`)에만**
  두고, 브리지와 tf가 같은 값을 읽게 해요.

## 6. 패키지 구조와 담당

패키지는 담당별로 나눠서, 서로의 패키지를 고칠 일이 거의 없게 해요. 공동
패키지(`pp_msgs`, `pp_bringup`)만 PR 리뷰에서 둘 다 승인해요.

    pp_ws/src/
    ├── pp_msgs/          # 공동: 메시지 정의 (수정은 합의 후)
    ├── pp_bridge/        # 김재원: carla_bridge (센서 발행, 제어 적용, LocalPlanner 제어기, 고장 주입), 시나리오 배치
    ├── pp_detection/     # 김재원: yolo_detector
    ├── pp_tracking/      # 이용재: fusion_tracker (카메라-LiDAR 거리, 추적, 속도)
    ├── pp_planning/      # 이용재: zone_manager, risk_evaluator, supervisor
    ├── pp_safety/        # 이용재: health_monitor, aeb_baseline (11/4 이관)
    ├── pp_eval/          # 이용재: rosbag에서 지표 계산, 그래프
    ├── pp_bringup/       # 공동: launch 파일, 파라미터 yaml, RViz 설정
    └── scenarios/        # 김재원: 시나리오·조건 격자 설정 파일

- **브랜치:** `main`은 항상 빌드되는 상태로 두고, 작업은
  `feat/<이름>-<내용>` 브랜치에서 한 뒤 PR로 합쳐요. 상대방 리뷰 1회 후
  합치기.

- **파라미터:** 임계값(0.3 s, a_brake, v_p 등)은 코드에 직접 쓰지 않고
  `pp_bringup/config/*.yaml`에 둡니다. 실험 조건을 바꿀 때 코드를 안
  건드리기 위해서예요.

- **스텁 노드:** 상대방 노드가 아직 없을 때는 같은 토픽에 고정값을 내는
  가짜 노드를 쓰세요(예: Supervisor 대신 항상 30 km/h를 내는 노드).
  그러면 각자 자기 부분을 끝까지 돌려 볼 수 있어요.

## 7. rosbag 녹화·공유 규칙

이용재는 김재원이 녹화한 rosbag으로 개발하므로, 파일 이름만 봐도 조건을
알 수 있게 해요.

- **이름:** `YYYYMMDD_<시나리오>_<조건>_seed<번호>` (예:
  `20261104_S2_d8m_vp2.0_seed1`)

- **같이 넣을 것:** 같은 폴더에 `meta.yaml` (시나리오 파라미터, 시드,
  맵, 센서 설정, 녹화한 코드의 git 커밋)

- **녹화 토픽:** 개발용 샘플은 `/clock`, `/tf`, `/tf_static`, `/ego/*`,
  `/map/*`, `/sim/*`. 실험용은 여기에 `/perception/*`, `/planning/*`,
  `/control/*`, `/system/*`까지 전부

- **형식:** mcap 저장 형식 + 압축. 용량이 큽니다: 카메라 1280×720 bgr8
  20 Hz 원본은 초당 약 55 MB, LiDAR 64채널(한 바퀴 약 3.1만 점, 11/5 실측)은 초당 약 10
  MB라 1분에 약 4 GB예요. 개발용 샘플은 20~30초로 짧게, 조건 격자 실험은
  영상을 빼고 녹화(실패 분석용 일부만 압축 영상 포함)

- **재생** **(수정, 11/3):** `ros2 bag play ``<폴더>`로 재생하고
  **`--clock`은 붙이지 않아요.** 녹화본에 브리지가 낸
  `/clock`(시뮬레이션 시간)이 이미 들어 있어서, `--clock`을 붙이면 녹화
  당시 실제 시각 기준의 `/clock`이 하나 더 나와 시계가 두 개가 돼요.
  노드는 `use_sim_time: true`로 실행

- **공유 위치:** 가안: 개발용 샘플은 공유 클라우드 폴더 pp_bags/, 수 GB
  이상은 연구실 PC에서 직접 복사나 외장 SSD

- **한계:** rosbag은 이미 일어난 주행이라 제동 명령을 바꿔도 이후 화면이
  바뀌지 않아요. 판단 로직의 최종 확인은 CARLA에 연결해서 해요(원격 접속
  포함)

## 8. 변경 절차와 합의할 열린 질문

**변경 절차:** 토픽·메시지를 바꾸려면 이 문서에 댓글로 제안 → 둘 다 동의
→ 문서 수정 → `pp_msgs` PR 순서로 해요. 필드 추가는 가볍게, 필드
삭제·의미 변경은 상대 코드가 깨지니 신중하게 해요.

**센서 설정 권한 (결정, 11/2):** 카메라·LiDAR 설정과 base_link 위치는
김재원이 초안을 정해 `sensors.yaml`과 이 문서에 기록해요. 이용재는 받은
데이터로 검증한 뒤 필요하면 조정을 제안해요. 아래 카메라·LiDAR·base_link
항목은 합의가 아니라 기록 대상이에요.

처음 만나서 아래를 정하면 이 문서를 확정할 수 있어요.

- [ ] **틱 진행 방식:** 브리지가 매 틱 `/control/target_speed`를 받을
  때까지 기다렸다가 다음 틱을 진행할지(결과 재현에 유리, 추천), 기다리지
  않고 계속 진행할지. → 결정: 락스텝 + 타임아웃 1초 (1절 참고)

- ☑ **카메라 설정:** 해상도(제안 1280×720: 800×600이면 30 m 앞 아이가 약
  15픽셀로 너무 작음. 어린이 보행자 키 실측 1.10 m 기준, 11/05 정정), FOV(제안 90°), 장착 위치. YOLO 처리 시간과 rosbag
  용량에 영향 → 결정(11/2, 김재원 설정·sensors.yaml): 1280×720, FOV 90°,
  차 중심 앞 1.5 m·높이 1.6 m. YOLO 1280·FP16 평균 약 19 ms 확인

- ☑ **LiDAR 설정:** 채널 수(제안 32), 초당 점 수(제안 약 64만), range 50
  m, 회전 20 Hz, 장착 높이 → 결정(11/4): 지금은 32채널 유지. 64채널은
  연구실에서 틱 속도와 아이 적중 점 수를 재서, 실시간 20 ticks/s가
  유지되면 64로 바꿈(김재원 측정) → **결정(11/5): 64채널, 초당 128만 점**. S2 dev(Epic, 화면 없음)
  측정: 틱 속도 32채널 18.7~24.7 / 64채널 18.8~23.2 ticks/s로 차이 없음(센서 누락 0). 아이 적중 점
  수(앞쪽, 평균) 12~14 m 4.5 → 9.0개, 10~12 m 3.8 → 9.5개, 8~10 m 9.2 → 19.0개로 약 2배. 처음 점이
  맞는 거리는 약 16 m로 같음. 한 바퀴 점 수 1.5만 → 3.1만. `sensors.yaml` 반영

- ☑ **base_link 위치:** CARLA 차량 중심(제안) vs 뒷바퀴 축. 정지
  여유(차량 전면~보행자) 계산에 차량 길이 절반을 더해야 하는지 포함 →
  가안: 차량 중심. 정지 여유는 평가에서 차량 전면(중심 + 길이/2)
  기준으로 계산 → 결정(11/4): 가안대로(브리지가 이미 차량 중심으로 발행)

- ☑ **주정차 차량 정보:** 지금처럼 `/map/static_obstacles`로 미리 줄지,
  다차로 확장에서 옆 차로 정지 차량을 어떻게 넣을지(인지 `objects`에서
  나오면 ZoneManager가 가림으로 바꿔야 함) → 가안: 갓길 주정차는
  지금처럼 사전 정보, 옆 차로 정지 차량은 objects에서 속도가 거의 0인
  차량을 ZoneManager가 가림으로 변환 (이용재) → 결정(11/4): 2단계로
  진행. ① 11/11 통합까지는 갓길·옆 차로 정차 차량 모두
  /map/static_obstacles(사전 정보)로 가림 계산 ② 그 뒤
  /perception/objects에서 속도가 거의 0인 차량을 가림으로 변환.
  ZoneManager 파라미터 occluder_source: map \| perception으로 둘 다
  지원해 비교 실험(사전 정보 vs 센서)에 씀

- ☑ **추적 담당 범위:** 차량·자전거도 `/perception/objects`로 낼지(확장
  기능을 위해 추천) → 가안: 냄. 처음엔 person만 채우고 확장 때
  car·bus·truck·bicycle 추가 → 결정(11/4): 검출 노드의 차량
  클래스(car·bus·truck, 필요하면 bicycle·motorcycle)는 11/11 통합 뒤,
  가림 2단계 시작 전에 염(김재원)

- ☑ **rosbag 공유 위치**와 첫 샘플 전달 날짜 → 가안: 공유 클라우드 폴더
  pp_bags/ (개발용 샘플), 큰 파일은 연구실 PC에서 직접 복사. 첫 샘플
  11/5(목)까지 → 결정(11/4): 가안대로. 샘플은 11/3 공유 폴더
  pp_bags/20261103_S2_samples/에 올림

- [ ] **확장 기능 담당:** 앞차 추종, 신호 교차로, 횡단보도·통학버스
  양보를 누가 맡을지 → 가안: 김재원 = 앞차 추종, 신호 교차로, 도로 환경
  3종 시나리오 / 이용재 = 횡단보도·통학버스·우회전 보행자 양보

- [ ] **첫 통합 날짜:** 스텁을 섞어서라도 브리지 → 인지 → 판단 → 제어가
  한 바퀴 도는 날 → 가안: 11/11(수)


## 2026-12-15 Fusion observation hold contract (additive, no pp_msgs change)

/perception/fusion_status is also a Risk input. Exactly one fusion_tracker status with
map header, the same ego tick/stamp, WARN level and observation_state=WITHHELD means
all sensor messages, headers, transforms and core input validation completed within
the Fusion deadline, but position/velocity could not be confirmed. It is not an empty
ObjectArray and not sensor health evidence. Other errors and missing status remain
missing/invalid input; human-readable message alone never authorizes this path.
Risk emits a current zero-speed request with FUSION_OBSERVATION_HOLD and the original
reason. Pedestrian memory and collision emergency remain active. Recovery requires
a window of 50 current consecutive ticks while stopped (<=0.1m/s), at least 40 complete
non-emergency frames (80%), the last 3 frames complete, and a >=2.45s simulation-time span.
An explicit hold stays zero speed and counts as a bad sample without clearing the window.
Movement, missing ticks or >250ms stamp gaps clear the window; duplicates do not advance it.
A new hold after release rearms the gate. Persistent unknown boxes never authorize motion.
The 80% threshold is an experimental liveness setting, not a probabilistic safety claim.
Unlocalized/truncated sidewalk detections have no validated off-path certificate and remain
holds; this is an explicit unsupported case, documented in docs/pr5_revision_20261216.md.
Health, estop and MRM/MRC/operator-reset protections remain in
Supervisor. Long explicit holds stay stopped; true loss still uses existing grace/latch.
Duplicate conflicting status/header, past ticks and mismatched stamps cannot recover.


### 2026-12-16 rules13 partial Fusion diagnostic clarification

The existing WITHHELD stop contract and recovery parameters are unchanged.
Partial Fusion now retains other validated measurements in its internal tracker
when a box fails DEPTH_SPREAD_TOO_LARGE or TRUNCATED_BOX. Those failed boxes
are never linked to stale anchors, and any such box still withholds the entire
ObjectArray. `withheld_only_box_indices` lists their original detection indices.
`excluded_unlocalized_boxes` means excluded from publication **with a global hold**,
not certified safe or off-path. Empty detection gaps do not certify free space.
No pp_msgs field or online GT input is added. See docs/rules13_followup_20261216.md.

### 2026-12-16 original replay capture provenance

Future captures also retain parameter dumps for fusion_tracker and health_monitor,
and rule_detector when rule_stops is enabled. Each dump is hash-bound in capture.json;
the rule model file hash is recorded separately from the C3 model hash. Missing
required dumps prevent capture verification. Existing /system/estop and /system/reset
inputs are recorded as causal events. No topic or pp_msgs schema changes are made.
These records do not certify ground geometry or turn a completed capture into a
scenario pass. Missing data in old bags is not filled from these future captures.

### 2026-12-16 measured LiDAR continuation trial

An opt-in partial Fusion trial can continue an already reliable person ID using
unique current exclusive compact LiDAR support, adjacent-frame 3D/box association
and locally measured ground support. It never obtains feet from a clipped box.
The inherited foot-to-surface offset is not a fresh foot measurement. Such
ObjectArray positions are conditional estimates, identified by
`lidar_continuation` in same-tick fusion_status, including IDs and position error.
Risk must wait for that terminal status, inflate the pedestrian footprint by the
reported error, and cap movement at the configured crawl speed. The existing
pedestrian memory/reentry/Health/emergency guards remain active. Ambiguous,
unobserved, unsupported ground or missing current support stays WITHHELD.
No pp_msgs change. This is an experimental measured-track continuation under
the existing tracker/body/ground model, not an all-direction reachability B
certificate; the old metric-bound B gate remains disabled without its contract.
Wire quality stays zero for continued positions, so unaware consumers retain
uncertainty. Only opted-in Risk can use current status-bound quality. Positive
clearance for such an ID requires a continuous current support trajectory on the
observed opposite side outside the inflated corridor, bounded measured spatial
spread, projected separation over the existing horizon, and no current approach/
entry hazard. Missing observations/ID discontinuity/route reset invalidate this
evidence. Elapsed time or healthy ratios alone never release an unknown identity.

### 2026-12-16 rules15 per-object evidence proposal (Draft)

The existing `ObjectArray` publication gate remains in force. A WITHHELD status may
add `object_evidence_v1`, a bounded JSON object with schema `troy.object-evidence.v1`,
the same tick/stamp, a per-process `stream_id`, current validated `known_objects`, and one `uncertain_objects`
entry per failed detection. Known objects retain their measured quality; neither
old positions nor zero-velocity hypotheses are called current measurements.
Each uncertain entry contains its original box/reason and, only when unique
association is corroborated by current exclusive SUPPORTED LiDAR depth, a recent
reliable anchor. Anchor time never advances on an uncertain detection. Clipped box
bottoms and conditional audit ground rays are not used to create these bounds.
Association/depth gates are not measured position-error bounds. Both nodes require
the same `uncertainty_bounds_contract` file before any metric bound can authorize
B movement. It binds the exact Camera/TF/ground model hash, explicit conservative
position-error/speed limits, and at least two hashed validation evidence files.
The files still require a human technical review of their validity and ODD scope.
No such validated contract was available for rules13/rules15. The default empty
path therefore keeps even otherwise plausible anchors in C (`METRIC_BOUND_NOT_VALIDATED`).
An absent new diagnostic key keeps the legacy zero-speed hold. Excessive,
malformed or conflicting evidence is invalid input and keeps the existing
missing-input/grace/fault path; it cannot masquerade as a healthy observation hold.
Missing/invalid inputs and TF failures keep the existing fault path.

Risk may process the current known subset while still constraining the whole
request. It classifies uncertain entries as A (reachable stopping corridor),
B (a corroborated last-position reachable ball is disjoint from the entire
stopping corridor), C (insufficient evidence), or D (invalid evidence/input).
Only an all-B assessment can request at most the configured limited speed; every
existing pedestrian memory, occlusion/rule cap, emergency and Supervisor protection
still applies. A/C/D request no movement. This is a stopping-horizon certificate,
not a free-space claim or permission for normal-speed recovery. Detector gaps
cannot retain a B certificate. The old recovery window remains for ordinary full
observations; no time/ratio change grants permission for an unknown object.
An unresolved identity is retained even if later detections are empty. Only a
current reliable measurement of the same bound track can retire its perception
constraint; Risk pedestrian memory is still independent. An identity cannot be
cleared by reusing a numeric ID after Fusion restarts. A current
matching Fusion stream is required before an ordinary ObjectArray retires a bound
constraint. Missing/conflicting identity evidence stays stopped or faults.
A box with no defensible
identity has no automatic clearance in this minimum implementation. Operator-led
reinitialization while safely stopped or a separately validated reidentification/
coverage provider is required; a node timeout or a healthy-frame ratio is not one.

`/planning/uncertainty_status` is an additive DiagnosticArray output (reliable,
depth 5, map header, same tick/stamp). It records per-object class, source anchor,
reachable radius, corridor clearance, cap and reason. Old consumers ignore the
new diagnostic key/topic and remain stopped. `pp_msgs` is unchanged. This proposal
requires the related reviewer and original replay/new CARLA gates before adoption.


Continuation opt-in additionally binds Risk to the validated object_evidence_v1
process stream_id from the same Fusion status/tick. A stream change permanently
invalidates this trial session until safely reinitialized; numeric ID reuse cannot
clear held risk. A malformed first status cannot establish the binding. Existing
held memory is retained and the existing input-fault/MRM protection applies.

A same-header explicit legacy WITHHELD status can omit continuation JSON when
Fusion cannot form partial evidence (for example overlapping boxes). Opted-in
Risk must retain the ordinary zero-speed observation-hold response in that case;
it cannot restore quality, clear memory or permit movement. An ordinary PUBLISHED
status missing the opted-in evidence remains invalid. This fallback preserves the
existing observation-hold/fault distinction and does not waive stream binding for
any positive continuation.
