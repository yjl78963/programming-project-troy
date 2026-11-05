# D10-1 주행 bag → JSON → 보고서·그래프

## 출발 상태

노트북에서 D9-5 그래프 검사 10개 통과와 PNG 표시 확인.
사용자는 실제 CARLA bag을 아직 받지 않았다고 답했다.
이번에는 합성 SQLite bag으로 변환기를 검증한다. CARLA·세 주행 알고리즘은 실행하지 않는다.
D10은 작업 묶음 번호다. 결과 폴더 기본값은 ~/pp_notes/day10이다.

## 입력과 변환

필수 토픽은 /ego/state(pp_msgs/msg/EgoState), /clock(rosgraph_msgs/msg/Clock),
/sim/events(pp_msgs/msg/SimEvent)이다. Ego와 이벤트는 map, 같은 tick·stamp여야 한다.
Ego tick은 연속이어야 하고 stamp는 증가해야 한다. 각 stamp에 대응하는 /clock이 필요하다.
bag 수신 시각은 주행 시간으로 쓰지 않는다. 시작 이벤트가 없거나 세션이 여러 개면 오류다.
scenario_start부터 route_finished까지 자른다. route_finished가 없으면 completed=false, 통과 시간은 null이다.
범용 거리 경계 판정·보간은 아직 없으며 이 브리지 이벤트 구간만 지원한다.
충돌 ID는 collision:tick:actor_id이며 중복 레코드를 거부한다.
브리지는 충돌 상대당 한 번만 보고하므로 이벤트 수를 모든 접촉 횟수라고 해석하지 않는다.
차량 전면 외곽/보행자 외곽 정보와 호스트 계측이 없으므로 front_clearance_m, processing_ns는 항상 null이다.

## Manifest v1

최상위: schema_version=1, policy, runs(세 항목).
각 run: bag_path, run_id, method, scenario_id, condition_id, seed, origin,
start_gate=scenario_start, finish_gate=route_finished, collision_log_complete.
method는 proposed/aeb/fixed_slow 각 하나이며 같은 조건·시드·구간이어야 한다.
bag_path 상대 경로는 manifest가 있는 폴더 기준이다. 같은 bag 경로를 세 방식에 재사용하면 거부한다.
completed를 manifest에서 지정할 수 없다. 실제 route_finished 이벤트에서 결정한다.
origin과 방법·조건 이름은 제공자의 선언이며 독립 폐루프 실행 여부는 별도 확인이 필요하다.
collision_log_complete 기본 예제는 false다. 읽을 수 있는 파일을 끝까지 읽었다고 충돌 로그가 완전한 것은 아니다.
true로 바꾸려면 전체 실행 구간의 충돌 수집·전달·기록 근거를 확인해야 한다.

## 실행·저장소

터미널 A, ~/programming-project-troy에서 bash scripts/check_driving_bags.sh.
스크립트가 Humble과 install/setup.bash를 source한다. 새 Python 파일은 colcon build가 필요 없다.
19개 검사 후 합성 bag 3개와 example_manifest.json을 자동 생성하고 실제 변환 CLI를 --plots로 실행한다.
SQLite 읽기·쓰기 검증을 했다. MCAP 실물 파일은 이번 단계에서 검증하지 않았다.
MCAP 자료를 받을 때는 ros-humble-rosbag2-storage-mcap 설치 여부를 확인한다.
플러그인이 없으면 STORAGE_PLUGIN_MISSING:mcap으로 알린다.
읽기는 SequentialReader를 사용하며 생성 시험의 READ_WRITE는 합성 bag 작성 로그다.
한 bag당 선택 토픽 100000개 메시지를 넘으면 SCAN_LIMIT_REACHED로 멈추고 부분 결과를 성공으로 표시하지 않는다.
메타데이터와 데이터 파일 해시를 남기며 읽는 동안 크기/수정 시각이 바뀌면 오류다.
출력 폴더를 원본 bag 내부로 지정하는 것도 거부한다.

## 결과와 한계

MANIFEST, OUTPUT_JSON, EVALUATION_DIR, PLOT_DIR, CONVERSION_DIR, RESULT_DIR를 출력한다.
변환 폴더: comparison_input.json, manifest_snapshot.json, conversion_report.json, evaluations/, plots/.
conversion_report에는 원본 bag 경로·파일 해시·선택 메시지 수·구간·충돌 완전성 선언이 남는다.
예제의 충돌 완전성은 false여서 충돌 수가 UNKNOWN이며, 정지 여유·처리 시간도 UNKNOWN이다.
나머지 숫자 역시 합성 데이터 산술 예제이고 알고리즘 성능이 아니다.
DRIVING_BAG_CHECK_PASS가 완료 기준이다. 데이터 제공 요청은 docs/driving_bag_handoff.md에 정리했다.
