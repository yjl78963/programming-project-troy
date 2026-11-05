# CARLA 녹화 자료 전달 (11/05, 김재원 → 이용재)

이용재의 "CARLA 센서 자료 인계 요청서"에 대한 답이다. 녹화본 자체에 들어 있는 값(시나리오 전문, 시드, 센서 설정, 소스 SHA)은 각 녹화본 폴더의 `meta.yaml`이 원본이고, 이 문서는 그 읽는 법과 녹화본에 없는 정보를 정리한다. 토픽·메시지 정의는 `docs/interface_agreement.md`가 원본이다.

모든 자료는 CARLA 시뮬레이터 센서 자료다. 실제 도로의 물리 센서 자료가 아니다.

## 1. 녹화본

위치: 공유 폴더 `pp_bags/20261105_handoff/` (연구실 PC `~/pp_bags/20261105_handoff/`). 폴더마다 `metadata.yaml`, `.mcap`, `meta.yaml`이 있고, `logs/`에 녹화·브리지·검출 프로브 로그가 있다.

| 폴더 | 장면 | 길이 |
|---|---|---|
| `20261105_S2_d25m_vp2_seed1` | 갓길 승합차(Sprinter) 뒤 아이 횡단, 낮·맑음. 앞부분은 사람 없음(아이가 차 뒤에 가려짐) → 자차 앞 25 m에서 아이 출발 → 약 16 m부터 카메라에 보임 → 건넌 뒤 다시 없음 | 약 15 s (294틱) |
| `20261105_S6_bus_d33m_vp2_seed1` | 자차 안쪽 차로, 바깥 차로에 버스 정차, 버스 앞으로 아이 횡단 | 약 15 s |
| `20261105_S2_d25m_vp2_F1_seed1` | S2와 같은 장면 + F1 고장: 경로 30 m 지점부터 카메라 토픽이 끊김(LiDAR·상태는 계속) | 약 15 s |

- 실행: Town10HD_Opt, 품질 Epic, 화면 없음(`-RenderOffScreen`), 자차는 스텁 Supervisor(항상 8.33 m/s)와 브리지의 LocalPlanner로 주행
- 아이 출발 거리는 시나리오 값(S2 8 m, S6 버스 16 m)에 17 m를 더한 값이다(검출 측정용으로 아이가 오래 보이게). 바뀐 시나리오 전문이 `meta.yaml`의 `scenario`에 있다
- 아이 출발 시각과 실제 거리: `/sim/events`의 `pedestrian_trigger`

## 2. 토픽

`--all`로 모든 토픽을 녹화했다.

| 구분 | 토픽 |
|---|---|
| 필수 | `/clock`, `/ego/state`, `/ego/camera/front/image_raw`, `/ego/camera/front/camera_info`, `/ego/lidar/points`, `/tf_static` |
| 추가 | `/tf`, `/map/route`, `/map/zones`, `/map/static_obstacles`, `/perception/detections`, `/control/target_speed`(스텁), `/control/cmd`(실제 적용 명령) |
| 평가 전용 | `/sim/gt/actors`, `/sim/gt/segments`, `/sim/events`, `/sim/fault` |

- `/perception/detections`: 기존 YOLO(yolo11n COCO 가중치, 입력 1280, FP16, 신뢰도 0.25, person만)를 녹화 중에 실시간으로 돌린 결과. 직접 학습한 모델은 아직 기본값이 아니다
- `/map/static_obstacles`: 가림 차량의 사전 정보(11/04 합의 1단계). 센서 추정 결과가 아니다. pose는 차량 3D 박스 중심, size는 길이·폭·높이
- `/sim/*`: 시뮬레이터 정답. 평가에만 쓰고 판단·제어 입력으로 쓰지 않는다(합의서 1절)

## 3. 설정·버전

- 환경: Ubuntu 22.04, ROS 2 Humble, CARLA 0.9.15(바이너리), Python 3.10
- `meta.yaml`: `scenario`(시나리오 YAML 전문), `seed`, `map`, `sensors`(`sensors.yaml` 전문), `git_commit`·`git_branch`·`git_dirty`(녹화 시점의 소스), `weather`, `topics`
- 시나리오 원본: `scenarios/s2_parked_crossing.yaml`, `s6_bus.yaml`, `s2_f1_camera_drop.yaml`

## 4. 보정·좌표

| 항목 | 값 |
|---|---|
| 카메라 | 1280×720 bgr8, FOV 90°, fx = fy = 640, cx = 640, cy = 360. 왜곡 없음(CARLA 이상 핀홀, `plumb_bob`, d = 0). `camera_info`에 같은 값 |
| 카메라 장착 | base_link 기준 x 1.5 m, y 0, z 1.6 m, 회전 0. 프레임 `camera_front`(x 앞, y 왼쪽, z 위), 영상 프레임 `camera_front_optical`(z 앞, x 오른쪽, y 아래) |
| LiDAR | 64채널, 초당 128만 점, 20 Hz(1틱에 1회전, 한 바퀴 약 3.1만 점), range 50 m, 수직 FOV +10° ~ −30°. 점 형식 x, y, z, intensity(float32 4개, 16바이트). 프레임 `lidar_top` |
| LiDAR 장착 | base_link 기준 x 0, y 0, z 2.0 m, 회전 0 |
| base_link | CARLA 차량 transform 원점 = 차량 중심, 지면 높이. ROS REP-103(x 앞, y 왼쪽, z 위). 차량 앞면은 base_link + 길이/2 |
| 좌표 변환 | CARLA → ROS 변환은 브리지에서만 한다(y·yaw·pitch 부호 반전, 도 → 라디안, LiDAR 점 y 반전). 녹화본의 모든 값은 이미 ROS 좌표 |
| tf | `/tf_static`(transient_local): base_link → camera_front → camera_front_optical, base_link → lidar_top. `/tf`: map → base_link(매 틱) |

## 5. 시간

- CARLA 동기 모드, Δt = 0.05 s. 매 틱 모든 센서가 정확히 한 번 발행
- `header.stamp` = 그 데이터가 나온 틱의 시뮬레이션 시간. pp_msgs 메시지의 `tick` = CARLA frame 번호
- 표준 메시지(Image, PointCloud2, CameraInfo)에는 `tick`이 없다. 같은 `header.stamp`의 `/ego/state`로 tick을 맞춘다
- 재생: `ros2 bag play <폴더>`, `--clock`은 붙이지 않는다(녹화본에 시뮬레이션 `/clock`이 있음). 노드는 `use_sim_time: true`
- 누락: S2·S6은 센서 누락 0(브리지 로그 `sensor misses 0`). F1은 `/sim/fault`에 시작 tick이 있고, 그 뒤 카메라 두 토픽만 없다

## 6. 평가용 정답(GT)

- `/sim/gt/actors`: 액터별 pose, velocity, size(어린이 보행자 0.5×0.5×1.1 m), `visible_pixels`, `visible_bbox`
- 가시성 정답: 카메라와 같은 위치·해상도·화각의 인스턴스 분할 카메라. 보이는 조각마다 액터 3D 박스를 영상에 투영해서, 픽셀이 가장 많이 들어가는 같은 종류 액터와 짝지음(CARLA 0.9.15는 인스턴스 ID ≠ 액터 ID)
- `/sim/gt/segments`: 보이는 조각 전부(맵에 원래 있는 주차 차량은 `actor_id` 0)
- 검출 평가에서 쓰는 "보임" 기준: `visible_pixels` ≥ 40이고 30 m 이내(`scripts/probe_detection.py`, `scripts/eval_detector.py`)

## 7. 함께 정리할 구현 조건 (김재원 쪽 답)

| 항목 | 김재원 쪽에서 줄 수 있는 것 |
|---|---|
| 첫 관측의 속도 | 브리지·검출은 속도를 주지 않는다. 판단 정책은 이용재 결정. 합의서 판단 규칙(27조 ②, "건너려는 중")과 맞추면 됨 |
| 지면·발 가시성 | 실행 중 입력으로 주는 것은 없다. 평가용으로는 `/sim/gt/segments` 박스 아랫변으로 확인 가능(GT라 실행 입력으로는 못 씀). 실행 중 추정은 검출 박스 아랫변 + 평지 가정(카메라 높이 1.6 m, `eval_detector.py`의 위험 구역 계산과 같은 방식) 또는 LiDAR 점 높이 |
| 법규·도로 문맥 | `/map/zones`(스쿨존 구간 s 10~90 m, 제한 속도 8.33 m/s)는 브리지가 시나리오 YAML에서 발행. 횡단보도 위치는 아직 없다 → 27조 ①(무신호 횡단보도 일시정지)에 필요하면 `ZoneMap`에 횡단보도 항목 추가를 합의서 절차로 제안해 주면 브리지에서 발행 |
| 보행자 소실 | 이용재 정책 |
| 차량 외곽·센서 가림 | 11/11 통합 뒤 검출 노드에 차량 클래스(car·bus·truck)를 연다(`Detection2D.class_name`). 3D 외곽은 fusion_tracker에서 LiDAR로. 그 전에는 `/map/static_obstacles`(사전 정보) |

`docs/pipeline_pending_decisions.md`는 저장소에 아직 없다. 이용재 쪽에서 올려 주면 같이 검토한다.

## 8. 한계

- 각 장면 1회 녹화. 같은 조건을 다시 녹화하면 결과가 같다(락스텝 동기 실행)
- 검출 토픽은 기존 COCO 모델 결과
- 정지 거리·충돌·처리 성능은 이 녹화본으로 확인하지 않았다(스텁은 항상 8.33 m/s, 감속 없음)
