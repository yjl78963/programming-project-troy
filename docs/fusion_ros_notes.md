# D6-4 FusionTracker ROS 수신·TF·객체 발행 시험

## 완료 상태와 이번 범위

사용자가 D6-3의 220개 검사와 FUSION_TRACKING_CORE_CHECK_PASS를 노트북에서 확인했다.
현재 사용자 보고상 CARLA 실행 환경과 rosbag이 모두 없다.
이번은 실제 ROS 메시지와 TF를 사용하는 합성 연동 시험이다. 실제 센서 정확도 검증이 아니다.
ROS 시나리오 15개, 기존 순수 코어 검사 220개, 설치된 실행 파일과 YAML 시작·종료를 확인한다.
D6은 작업 묶음 이름이다. 실제 작업 날짜와 구분한다.

## 토픽과 처리

| 방향 | 토픽 | 메시지 | 처리 |
|---|---|---|---|
| 입력 | /ego/state | pp_msgs/EgoState | 기준 tick/stamp, 현재 map 자세 |
| 입력 | /ego/camera/front/image_raw | sensor_msgs/Image | 같은 시각 영상 수신·크기·버퍼 확인 |
| 입력 | /ego/camera/front/camera_info | sensor_msgs/CameraInfo | 0 왜곡 pinhole 보정, 영상과 크기 일치 |
| 입력 | /ego/lidar/points | sensor_msgs/PointCloud2 | XYZ FLOAT32/64, endian·stride·padding 확인 |
| 입력 | /perception/detections | pp_msgs/Detection2DArray | 기준 틱·시각의 검출 박스 |
| 입력 | /tf, /tf_static, /clock | 표준 메시지 | 센서 강체 변환과 ROS 시계 |
| 출력 | /perception/objects | pp_msgs/ObjectArray | 확인된 현재 객체 또는 성공한 빈 검출 |
| 출력 | /perception/fusion_status | diagnostic_msgs/DiagnosticArray | tick·session·scope·발행/보류 사유 |

PointCloud2/Image/CameraInfo는 stamp를 기준 Ego의 tick에 대응시킨다. 검출은 tick을 먼저 맞추고 stamp도 검사한다.
지도 변환은 현재 Ego.pose, 센서 변환은 해당 시각의 TF를 사용한다. y를 다시 반전하지 않는다.
위치·거리 m, 속도 map XYZ m/s다. Object.distance는 추정 바닥 중심과 Ego 기준점 사이 3차원 거리다.
현재 코드가 지원하는 모델은 person의 박스·지면 교차다. 차량 위치 추정은 별도 후속 작업이다.

## 발행·보류 규칙

- 같은 틱의 필수 입력과 유효한 TF/보정이 필요하다. 미수신을 정상 빈 배열로 만들지 않는다.
- 명시적인 지면/발 조건 제공자가 필요하다. 일반 실행 main에는 아직 없으므로 정상 객체 발행을 보류한다.
- 검사만 Python 생성자에 합성 제공자를 주입한다. 실행 파라미터로 발 조건을 무조건 True로 만드는 옵션은 없다.
- 첫 관측이나 속도 미확정에서는 VELOCITY_UNCONFIRMED 진단만 발행한다. 0m/s로 꾸미지 않는다.
- 두 유효한 연속 관측 후 현재 객체 전체의 속도 품질이 확인되어야 ObjectArray를 발행한다.
- 실제로 받은 검출 0개와 유효한 빈 점군은 EMPTY_DETECTIONS일 수 있다. 검출이 있는데 지지 점이 없으면 보류한다.
- 과거·미관측 추적은 ObjectArray에 복사하지 않는다. ID 퇴역은 Risk의 양보 해제 근거가 아니다.
- 첫 Ego 수신부터 steady clock 0.4s가 시험용 자체 기한이다. 중복 수신으로 기한을 늘리지 않는다.
- ROS 시계 기준 Ego/sensor stamp 지연은 별도 시험 문턱 0.3s로 검사한다. 실제 수신 기한과 서로 다른 시계다.
- 늦은 입력/계산으로 완료 틱을 다시 열지 않는다. 실제 대용량 센서 처리시간은 아직 검증하지 않았다.
- 세션 역행은 캐시/TF를 비우고 추적기를 초기화한다. 같은 프로세스의 ID 할당기는 보존한다.
- 재시작 시험은 TF와 현재 입력을 다시 발행한다. 분산 프로세스의 세션/ID 영속성은 아직 필요하다.
- 기동 때 객체 발행을 보류하는 동작을 전체 차량의 출발 정책으로 합의한 것은 아니다. 전체 주행 launch에 자동 편입하지 않는다.

## 검사 조건과 남은 작업

검사는 검은 합성 영상과 직접 만든 검출 박스를 보낸다. YOLO 모델 추론은 실행하지 않는다.
합성 LiDAR 3점과 평지·발 조건을 사용하므로 인지 정확도나 실제 보행자 가시성을 평가하지 않는다.
GT 토픽을 구독하지 않으며 SpeedRequest/차량 제어 명령을 발행하지 않는다.
문턱·차량/센서 위치·최대 점 수는 개발 시험값이다. 실제 보정·처리시간·정확도는 별도 검증이 필요하다.
실제 지면/발 조건 제공, 초기 속도 미확정의 품질 전달과 전체 기동 정책, 세션 합의가 남아 있다.
Risk 법규/도로 경계/생산자 설정 입력도 여전히 별도 미구현이다.

## 노트북 실행

다른 시험 노드를 종료하고 저장소 루트에서 bash scripts/check_fusion_ros.sh를 실행한다.
터미널 A 하나면 된다. 검사기가 FusionTracker·시험 발행기·수신기를 만들고 종료한다.
정상 완료는 15개 PASS와 FUSION_ROS_CHECK_PASS다. RESULT_DIR/summary.json과 실행 로그를 보관한다.
코어 220개 검사는 bash scripts/check_fusion_tracking_core.sh로 따로 실행할 수 있다.
일반 실행 ros2 run pp_tracking fusion_tracker는 실제 조건 제공자 미구현으로 UNKNOWN을 유지한다.
