# D7-4 별도 프로세스 ROS 통합

## 목적과 출발 상태

사용자가 D7-3 BAG_RECOMPUTE_CHECK_PASS와 검사 5개 통과 화면을 제공했다. 노트북 원본 로그는 미수집이다.
기존에는 한 프로세스에 노드 5개를 넣었다. 이번에는 다섯 Python 자식 프로세스에서 실제 노드를 각각 실행한다.
입력 발행·결과 수신·실행 관리는 별도 부모 프로세스가 맡는다. 알고리즘·메시지·기존 판단 정책은 변경하지 않는다.
일반 실행용 노드의 미구현 조건 제공자를 정상으로 바꾸지 않는다. 이 실행기는 명시적인 합성 시험 전용이다.

## 실행 순서

1. 이전 시험을 종료하고 저장소 루트에서 bash scripts/check_multiprocess.sh를 실행한다.
2. 가장 최근에 통과한 D7-2 bag을 선택하고 기록 당시 src/ 소스·메시지·설정 버전을 확인한다.
3. FusionTracker, HealthMonitor, ZoneInfoManager, RiskEvaluator, Supervisor를 서로 다른 PID로 실행한다.
4. 실제 ROS 그래프의 발행 노드 이름·개수와 자식 프로세스 PID를 검사한다.
5. bag의 정적 TF·지도·경로를 전달하고 각 작업자의 준비 상태를 확인한다.
6. 작업자 5개가 같은 /clock을 적용했는지 확인한 뒤 21틱의 입력 11토픽을 전달한다.
7. 매 틱의 출력을 기다리고 실제 노드가 계산한 출력 8토픽을 원본과 비교한다.
8. 비교 완료 후 Risk 프로세스를 의도적으로 종료해 실행기의 종료 감지를 확인한다.
9. 실행기가 자신이 만든 자식 프로세스를 모두 종료하고 확인한다.

종료 감지는 실행기 관리 기능 검사다. 주행 중 Risk 고장에 대한 차량 정지 성능을 검증한 것은 아니다.
기록된 출력 토픽을 대신 발행하지 않는다. bag의 입력 값·개수와 새 출력 값·개수를 비교한다.
Fusion 진단의 시험 scope 표시는 구분한다. 발·지면·법규·도로 경계는 D7-3과 같은 합성 조건이다.
Risk가 사용하는 구역 범위는 같은 zone_manager.yaml에서 읽고 기록 당시 설정과 일치하는지 검사한다.
YOLO는 실행하지 않고 bag의 검출을 사용한다. Ego.speed=0이며 실제 정확도·제동·20Hz 성능은 미검증이다.
틱별 대기와 작업자 확인이 있는 재계산 시험으로 원래 벽시계 간격을 재현하지 않는다.

## 영상 전송 설정

프로세스를 나눈 초기 클라우드 시험에서는 큰 Image가 전달되지 않아 WAIT_IMAGE와 센서 누락이 발생했다.
scripts/fastdds_local.xml에서 공유 메모리 전송과 UDP 인터페이스 127.0.0.1을 지정한 후 같은 자료로 통과했다.
시험 스크립트는 rmw_fastrtps_cpp, ROS_DOMAIN_ID=90과 이 XML을 자식 프로세스에 함께 적용한다.
검증한 조합은 ROS_LOCALHOST_ONLY=0과 이 XML 구성이다. UDP는 XML에서 루프백으로 제한한다.
현재 셸 전체의 설정은 바꾸지 않고 실행 스크립트와 그 자식 프로세스에 적용한다.
센서 QoS·상태 판정 기한을 완화하거나 영상 크기를 바꾸어 통과시킨 시험이 아니다.

## 결과와 오류 확인

결과는 ~/pp_notes/day7/multiprocess_<임의문자>/에 저장한다. 원본 bag과 원본 결과는 보존한다.

| 파일 | 내용 |
|---|---|
| summary.json | 원본 bag·작업자 PID·토픽 개수·성공 여부 |
| ticks.csv, frames.json | 틱별 객체·위험 판단·목표 속도·모드 |
| fusion_tracker.log | 융합 노드 실행 로그 |
| health_monitor.log | 센서 상태 노드 실행 로그 |
| zone_manager.log | 구역·지도 가림 노드 실행 로그 |
| risk_evaluator.log | 위험 판단 노드 실행 로그 |
| supervisor.log | 최종 목표 속도 노드 실행 로그 |
| 상위 폴더의 multiprocess.*.log | 전체 실행 로그 |

Worker exited 오류는 표시된 작업자 로그부터 확인한다. 성공 시험의 의도적인 종료는 PASS worker_exit_detected로 표시한다.
No passed D7-2 bag found는 기존 bag·summary.json·source_hashes.json 보존 여부를 확인한다.
Source/config changed는 기록 후 달라진 파일명을 확인하고 실패 로그에 남긴다.
XML 파싱 오류·WAIT_IMAGE·시간 초과·출력 불일치가 있으면 최종 PASS로 처리하지 않는다.
MULTIPROCESS_CHECK_PASS는 합성 재계산의 프로세스 분리 통과다. 실제 센서 입력 제공·차량 폐루프 시험과 정책 합의는 남아 있다.
