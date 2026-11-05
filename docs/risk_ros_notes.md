# D5-4 Risk 실제 ROS 토픽 연결 시험

## 출발 상태와 완료 기준

- 사용자가 D5-3 `RISK_INTEGRATION_CHECK_PASS` 및 160개 검사 통과를 확인했다.
- 이번 단계는 실제 ROS 노드 4개(Risk, ZoneInfo, Health, Supervisor)를 합성 입력으로 연결한다.
- `RISK_ROS_CHECK_PASS`와 17개 시나리오의 PASS가 이번 완료 기준이다.
- 실제 CARLA 주행 성능, 제동 성능, 실제 센서 인식 성능을 검증하는 단계는 아니다.

## 입력과 출력

| 방향 | 토픽 | 메시지 | 처리 |
|---|---|---|---|
| 입력 | `/ego/state` | `pp_msgs/EgoState` | 틱의 기준, map 위치와 route_s 일치 확인 |
| 입력 | `/perception/objects` | `pp_msgs/ObjectArray` | 같은 틱/시각/map 좌표의 추적 객체 |
| 입력 | `/planning/zone_info` | `pp_msgs/ZoneInfo` | 제한 속도, 지도 가림 후보 |
| 입력 | `/system/health` | `pp_msgs/SensorHealth` | 실제 HealthMonitor의 센서 수신 판정 |
| 입력 | `/map/route` | `nav_msgs/Path` | 정적 경로, transient_local |
| 입력 | `/clock` | `rosgraph_msgs/Clock` | 시뮬레이션 시각 |
| 출력 | `/planning/speed_requests` | `pp_msgs/SpeedRequest` | source=risk, 속도 m/s, emergency |
| 출력 | `/planning/risk` | `pp_msgs/RiskState` | 표현 가능한 정상 판단일 때만 발행 |

거리 m, 속도 m/s, 시간 s. 객체 map 위치/속도를 경로의 s와 횡방향으로 투영한다.
Object.distance를 route_s로 사용하거나 bridge에서 변환된 y를 다시 반전하지 않는다.
같은 tick을 모은 다음 stamp와 frame_id를 검사한다. 중복 메시지는 유효시간을 늘리지 않는다.
객체 배열이 실제로 도착하고 길이가 0이면 빈 검출이다. 배열이 미수신이면 정상 판단을 보류한다.
낮은 신뢰도의 보행자를 버리지 않고 보수적으로 양보한다. 놓친 보행자는 빈 배열로 해제하지 않는다.
동일 ID의 확실한 이탈 관측 2틱이 있어야 해제한다. 센서 장애일 때 해제하지 않는다.
가림 후보는 차량 후단+여유가 지날 때까지 유지한다. Zone의 rear_buffer는 3m 시험값이다.
Risk 자체 계산 기한은 steady clock 0.6s, Supervisor 입력 기한은 0.8s이다.
늦은 계산 결과와 변환 실패는 정상 출력으로 보내지 않는다.

## 반드시 구분할 미구현 항목

- 법규 정지 여부와 실제 도로 경계를 제공하는 운용 입력 경로는 아직 없다.
- 독립 실행 `risk_evaluator`는 rule/profile 입력 제공자가 없어 정상 주행 요청을 보류한다.
- 이번 시험만 법규 여부/도로 경계의 명시적인 가상 제공자를 넣는다.
- 시험 profile은 같은 프로세스에서 실제 ZoneInfo 노드의 고정 설정을 읽는다.
- 실제 분산 실행에서 생산자 설정을 검증/전달하는 연결은 추후 구현해야 한다.
- 법규 여부를 미수신 상태에서 False로 기본 처리하지 않는다.
- 지도 가림의 실제 해소 판정과 PASS_FIRST 제어 선택은 구현되지 않았다.
- min_ttc=1000000.0은 미계산을 뜻하는 임시값이다. 실측 TTC나 진입 시간이 아니다.
- 제동/차량 치수/신뢰도 문턱은 개발 시험값이며 실측 검증이 필요하다.
- 실제 FusionTracker 출력과 CARLA 연결은 이번 시험에 포함되지 않는다.

## 노트북 실행

다른 시험 노드를 Ctrl+C로 종료한다. 저장소 루트에서 아래를 실행한다.

```bash
bash scripts/check_risk_ros.sh
```

다른 터미널은 필요 없다. 시험기가 노드 4개와 가상 입력을 시작하고 종료한다.
정상 시나리오, 빈 객체, 가림 감속, 보행자 유지/해제, 낮은 품질,
미수신/잘못된 틱·시각·좌표·객체, 센서 6틱 누락, 미확인 법규/설정,
법규 정지와 긴급 OR, 회전 경로, 차량 후단, 늦은 수신/중복,
미확인 도로 경계, 모호한 경로, 입력 제공자 실패, 계산 지연을 검사한다.

완료 후 `RESULT_DIR/summary.json`과 출력된 `risk_ros.*.log`를 보관한다.
의도적으로 만든 WARN은 있을 수 있지만 Traceback, 실패 사례, CHECK_FAIL은 정상 완료가 아니다.
현재 단계 통과 후 실제 입력 제공 경로와 FusionTracker 연동을 준비한다.
