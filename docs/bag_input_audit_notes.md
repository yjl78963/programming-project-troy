# D8-1 센서 자료 인수 점검

D8은 작업 묶음 번호다. 이번은 실제 자료를 받기 위한 읽기 전용 점검 도구를 준비하는 단계다.
기본 실행은 이전 D7-2 합성 bag을 선택한다. 입력 파일을 읽고 별도 day8 폴더에 보고서를 쓴다.
ROS 노드·CARLA·YOLO·bag play는 실행하지 않는다. 기존 노드와 메시지를 변경하지 않는다.

## 실행

저장소 루트에서 bash scripts/check_bag_input_audit.sh --self-check를 실행한다.
필수 토픽 6종, 메시지 형식·수신 수, 같은 Ego 시각의 센서·시계, 좌표계, 정적 TF 연결, 보정값과 점군 배치를 검사한다.
카메라 왜곡이 남은 영상 등 현재 Fusion 구현과 호환되지 않는 자료는 확인 필요로 표시한다.
검출은 선택 토픽이다. 있으면 tick·stamp를 확인하며, 없으면 검출 실행이 필요하다고 해석한다.
빈 검출 배열 수·미수신 수, 빈 점군 수·미수신 수를 각각 기록한다.
실제 외부 보정 정확도·원점 의미·TF 시간 유효성·YOLO 품질·지면 조건·법규 의미는 이 도구로 검증하지 않는다.
정적 연결 그래프 검사는 실제 tf2 운용 시험과 구분한다. /tf를 사용하는 임의의 다른 구조까지 지원하는 도구가 아니다.

## 결과

| 출력 | 의미 |
|---|---|
| BAG_AUDIT_TOOL_CHECK_PASS | 정상 자료에서 만든 시계·영상 누락, 좌표계·TF·보정 오류를 감지 |
| BAG_INPUT_AUDIT_PASS | 읽은 자료가 현재 저장소의 입력 형식 검사에 통과 |
| BAG_INPUT_AUDIT_NEEDS_ATTENTION | 누락·시간·좌표·지원 형식 등의 확인 항목 존재 |
| BAG_INPUT_AUDIT_ERROR | 경로·플러그인·메시지 정의·파일 읽기 등의 오류 |

DATA_ORIGIN은 sidecar의 합성 선언 또는 unverified다. 녹화 출처를 자동 판별했다고 주장하지 않는다.
REAL_SENSOR_ACCURACY=NOT_EVALUATED는 정상 출력이다. 형식 통과가 정확도나 운용 준비 완료는 아니다.
정확도 평가에는 별도의 기준 정답과 평가 기준이 필요하다.
최대 200000메시지 또는 Ego 5000개에서 중단하면 complete_scan=false와 SCAN_LIMIT_REACHED를 남기고 통과로 처리하지 않는다.
점군 점 수 제한은 현재 fusion_tracker.yaml의 max_points를 사용한다.

보고서는 ~/pp_notes/day8/bag_input_audit_<임의문자>/report.json과 report.md다.
팀원 전달용 요청서는 docs/sensor_data_handoff.md에 있다. 이 작업으로 팀원에게 메시지를 보내지는 않았다.
원본 bag·센서 설정·소스 버전을 함께 보관한다. bag과 모델을 소스 저장소에 추가하지 않는다.

실제 자료 수령 후에는 --self-check를 빼고 --bag에 받은 bag 폴더를 지정한다.
MCAP는 rosbag2-storage-mcap 플러그인이 필요하다. 이번 검증 자료는 sqlite3이며 실제 MCAP 수령 검증은 남아 있다.
실제 bag은 D7-3/D7-4의 합성 전용 재계산기에 바로 넣지 않는다. 먼저 보고서와 제공 조건을 확인한다.
