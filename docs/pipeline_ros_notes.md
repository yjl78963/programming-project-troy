# D7-1 합성 인지·판단·안전 ROS 연결

## 출발 상태와 범위

사용자 노트북에서 D6-4 FUSION_ROS_CHECK_PASS를 확인했다.
이번은 기존 FusionTracker, HealthMonitor, ZoneInfoManager, RiskEvaluator, Supervisor 노드 5개를 연결한다.
검사기 한 프로세스의 executor에서 실제 노드와 ROS 토픽을 사용한다. 분산 프로세스 성능 시험은 별도다.
코어·메시지·실행 정책을 바꾸지 않고 새 통합 시험기를 추가한다. D7은 달력 날짜가 아닌 작업 묶음이다.
ROS 시나리오 12개를 실행하며, 성공 표시는 PIPELINE_ROS_CHECK_PASS다.

## 실제로 연결하는 경로

합성 Image/CameraInfo/LiDAR/Detection2DArray/Ego/TF → FusionTracker → ObjectArray → RiskEvaluator
합성 지도·경로 → ZoneInfoManager → ZoneInfo와 SpeedRequest(source=zone)
Image/LiDAR/Ego/clock → HealthMonitor → SensorHealth
RiskEvaluator → SpeedRequest(source=risk), RiskState
Supervisor → TargetSpeed, DrivingMode

시험 발행기는 ObjectArray·SpeedRequest·TargetSpeed를 대신 발행하지 않는다.
객체 발행자는 Fusion 하나, 속도 요청 발행자는 Zone과 Risk 두 개, 목표 속도 발행자는 Supervisor 하나인지 확인한다.
발·지면·법규·도로 경계는 명시적인 합성 조건이다. 실제 정보 제공자가 구현됐다는 뜻은 아니다.
Risk의 후보 후미 보존 범위는 같은 프로세스의 실제 ZoneInfoManager 고정 설정에서 확인한다.
일반 실행용 노드의 조건 제공자나 기존 동작 정책을 자동 변경하지 않는다.

## 시나리오와 기대 결과

| 사례 | 정상으로 확인할 결과 |
|---|---|
| 정상 빈 검출 | ObjectArray=[], Risk FREE, 목표 속도 12m/s |
| 스쿨존 | 목표 속도 8m/s와 SCHOOL_ZONE |
| 지도 가림 | 제한 12m/s보다 작은 가림 속도 약 5.381m/s 선택 |
| 첫 보행자 관측 | Fusion 속도 미확정 → Risk 요청 부재 → 0.8s 기한 후 MRM·0m/s·emergency=true |
| 정지 유지/리셋 | 이른 리셋 거부, 합성 정지 확인과 정상 입력 후 명시적 리셋 수락, 같은 틱은 0m/s 유지 |
| 보행자 양보 해제 | 리셋으로 보행자를 무시하지 않음. 같은 ID의 확실한 이탈 관측 후에만 정상 요청 복구 |
| 주행 요청 중 새 보행자 | 이전 틱 FREE를 재사용하지 않고 속도 미확정에서 정지 |
| 카메라·LiDAR 누락 | 명시적인 센서 저하/고장 근거로 0m/s·emergency=false, 수신 복구만으로 출발하지 않음 |
| 검출 결과 미수신 | 원시 센서 수신은 정상이어도 판단 입력 누락으로 최대 제동 요청 |
| 검출은 있으나 점군 지지 없음 | 빈 점군 수신을 센서 미수신으로 혼동하지 않고 위치 미확정으로 정지 |
| 법규 문맥·경로 누락 | 정상 빈 인지가 있어도 전체 FREE로 만들지 않음 |
| 보행자 소실 | Fusion의 빈 결과·추적 ID 퇴역으로 Risk의 기존 양보 기억을 지우지 않음 |

시간 문턱은 Fusion 0.4s, Risk 0.6s, Supervisor 0.8s이며 각 Ego 첫 수신의 steady clock 기준이다.
센서 누락은 6틱 규칙과 별도로 1초 실제 시간 watchdog도 적용한다. 더 일찍 고장이 판정될 수 있다.
MRC 정지 확인은 합성 Ego의 speed=0과 stamp 진행을 사용한다. 실제 제동/정지 성능 측정이 아니다.
합성 stamp 간격은 0.1초다. 실제 실행 주기나 20Hz 처리 성능을 검증한 값이 아니다.

## 이번에 해결한 것과 남은 것

실제 ROS 메시지 경로로 인지 결과가 판단·목표 속도까지 전달되는지 확인한다.
첫 속도 미확정에 따른 MRM은 현재 규약의 보수적 실패 처리다. 운용 기동 정책이 완성됐다는 뜻은 아니다.
새 보행자는 운행 중에도 처음 관측되므로 단순한 기동 대기만으로 미확정 속도 문제가 해결되지 않는다.
미확정 품질 표현과 Risk의 정지 요청 분류는 실제 연결 전에 팀이 구체적으로 정리해야 한다.
기억한 보행자를 영구 소실한 경우 계속 양보한다. 운영자 복구/양보 해제 근거는 아직 미구현이다.
/system/reset은 Supervisor 정지 유지 해제 조건만 검사하며 Risk의 보행자 기억을 지우는 명령이 아니다.
검은 영상과 직접 만든 박스·LiDAR를 사용한다. YOLO 추론, 실제 센서 정확도, 차량 제어기·동역학은 검증하지 않는다.
CARLA 실행 환경과 rosbag은 사용자 보고상 아직 없다. 실제 자료 확보 후 정확도·처리시간 평가가 필요하다.

## 노트북 실행과 결과

다른 시험 노드를 종료하고 저장소 루트에서 bash scripts/check_pipeline_ros.sh를 실행한다.
터미널 A 하나에서 자동으로 노드 5개와 시험 발행기·수신기를 시작하고 종료한다.
12개 PASS와 PIPELINE_ROS_CHECK_PASS가 완료 기준이다. 의도적으로 만든 WARN과 리셋 거부 로그가 있을 수 있다.
JSON에는 Fusion 상태/객체, Health, Zone/Risk 요청, RiskState, 목표 속도와 모드가 함께 저장된다.
기본 ~/pp_notes/day7/의 RESULT_DIR/summary.json과 실행 로그를 보관한다.
