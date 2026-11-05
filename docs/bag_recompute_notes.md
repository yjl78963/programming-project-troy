# D7-3 저장된 합성 입력으로 재계산

## 목적과 출발 상태

사용자가 D7-2 BAG_ROUNDTRIP_CHECK_PASS 화면을 제공했다. 노트북 원본 로그는 미수집이다.
이번에는 이전 bag의 입력 11토픽을 ROS로 재발행하고 실제 노드 5개에서 출력 8토픽을 새로 계산한다.
이전 단계처럼 저장된 출력까지 재생하는 시험과 구분한다. 기존 노드·메시지·판단 정책은 변경하지 않는다.

## 실행 방식

1. ~/pp_notes/day7에서 가장 최근에 통과한 D7-2 합성 bag을 찾고 SOURCE_BAG를 출력한다.
2. metadata.yaml, source_hashes.json, summary.json과 21틱·19토픽의 내용을 검사한다.
3. 기록 당시 src/ 소스·메시지·설정의 SHA-256이 현재 저장소와 같은지 확인한다.
4. FusionTracker, HealthMonitor, ZoneInfoManager, RiskEvaluator, Supervisor를 새 상태로 시작한다.
5. 정적 TF·지도·경로를 bag에서 발행하고 준비 상태를 확인한다.
6. 각 틱의 /clock 적용을 확인한 뒤 같은 틱의 Ego·영상·CameraInfo·점군·검출을 전달한다.
7. 해당 틱의 출력을 확인한 뒤 다음 틱으로 진행한다. 기록된 리셋은 틱 2와 8의 처리 후 적용한다.
8. 새 출력의 값·틱·개수를 원본 출력과 비교하고, 목표 속도 변조도 검사기가 감지하는지 확인한다.

원시 센서 자료 외에 bag에 있던 검출 박스·지도·리셋도 입력으로 사용한다. YOLO를 다시 실행하지 않는다.
실제 노드는 한 프로세스의 SingleThreadedExecutor에서 실행한다. 분산 프로세스 통합 검사는 별도다.
발·지면·법규·도로 문맥은 D7-2와 같은 명시적 합성 조건을 주입한다. 실제 정보 제공자 구현을 뜻하지 않는다.
이 도구는 해당 21틱 합성 사례 전용이다. 임의의 팀원 bag이나 실제 센서 bag에 그대로 적용하지 않는다.

## 결과 출처와 비교 범위

입력 발행기는 /perception/objects, /planning/risk, /planning/speed_requests,
/control/target_speed 등 저장된 출력의 발행을 거부한다.
실제 ROS 그래프에서 입력 발행자가 하나이고 출력 발행자 이름·개수가 실제 노드와 맞는지도 확인한다.
입력은 bag과 필드 값·개수가 같아야 한다. 시각·센서 데이터·객체 속도를 임의로 다시 만들지 않는다.
새 객체·Health·ZoneInfo·Risk·속도 요청·목표 속도·모드의 전체 필드 값과 중복 개수를 비교한다.
Fusion 진단은 틱·시각·레벨·이유·세션을 비교하고 시험 실행의 scope 표시는 구분해 둔다.
직렬화 CDR의 패딩 바이트는 메시지 내용 비교에서 제외한다.
틱별 대기 때문에 기록 당시 벽시계 간격을 재현하지 않는다. 처리 지연·20Hz 성능·동적 차량 반응은 미검증이다.
Ego.speed=0, 검은 영상과 합성 검출·점군으로 실제 정확도나 제동 성능을 주장할 수 없다.

## 실행과 보관

다른 시험 노드를 종료하고 저장소 루트에서 bash scripts/check_bag_recompute.sh를 실행한다.
터미널 하나를 사용하고 노드는 자동으로 시작·종료한다. ROS_DOMAIN_ID=89, 로컬 전용이다.
원본 bag과 원본 결과는 보존하고 새 ~/pp_notes/day7/bag_recompute_<임의문자>/에 결과를 쓴다.

| 결과 파일 | 내용 |
|---|---|
| summary.json | 원본 bag 경로, 재계산 범위·성공 여부, 토픽별 개수 |
| ticks.csv | 틱별 객체 수·ID·위치·속도·판단·목표 속도·모드 |
| frames.json | 같은 내용을 JSON으로 저장 |
| 상위 폴더의 bag_recompute.*.log | 실행 로그 |

CSV의 빈 객체 수는 해당 틱의 ObjectArray 미발행이고 0은 정상 빈 결과다. 첫 틱의 미확정 속도를 0으로 채우지 않는다.
특정 bag 선택은 bash scripts/check_bag_recompute.sh --bag "결과폴더/synthetic_chain"을 사용한다.
버전 불일치·메시지 누락·출력 불일치는 실패로 남긴다. 다음 단계의 실제 자료 검토와 정책 합의 항목은 여전히 필요하다.
