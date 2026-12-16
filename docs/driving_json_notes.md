# D9-4 주행 기록 JSON 검증·평가

## 출발 상태와 범위

사용자 화면에서 D9-3 DRIVING_METRICS_CORE_CHECK_PASS와 18개 검사 통과 확인.
이번 단계는 기존 지표 코어를 파일 입력 및 명령행 실행에 연결한다.
검사는 합성 숫자를 JSON 파일에 저장한 뒤 실제 평가 명령을 실행한다.
세 주행 알고리즘·ROS·CARLA는 실행하지 않는다. rosbag 변환기는 아직 없다.

## 입력 형식 v1

최상위 필드: schema_version=1, units, policy, runs.
units는 stamp_ns=ns, speed_mps=m/s, accel_mps2=m/s^2,
front_clearance_m=m, processing_ns=ns이다. 단위를 임의로 변환하지 않는다.
policy는 v_stop_mps, stop_hold_s, max_sample_gap_s를 모두 명시한다.
runs는 proposed/aeb/fixed_slow 각 1개이며 다음 필드를 모두 포함한다.

- run_id, method, scenario_id, condition_id, seed, origin, start_gate, finish_gate
- samples, completed, collisions, collision_log_complete
- Sample: tick, stamp_ns, speed_mps, accel_mps2, front_clearance_m, processing_ns
- Collision: event_id, stamp_ns

정지 여유·처리 기간·충돌 기록을 모르면 해당 값에 null을 명시한다.
collisions=null이면 collision_log_complete=false여야 한다.
collisions=[]와 collision_log_complete=true는 전체 기록 구간의 충돌 로그가 완전하며 이벤트가 없다는 선언이다.
단순히 충돌 토픽이 보이지 않았다는 이유로 이 값을 true로 지정하면 안 된다.
completed=true는 끝 샘플이 정한 도착 지점이라는 외부 근거가 있을 때만 지정한다.
지점 통과 시각 판정·보간, 차량 외곽과 GT로 여유 계산, 호스트 처리 계측은 아직 어댑터에서 구현해야 한다.

잘못된 단위, 누락·알 수 없는 필드, 중복 JSON 키, NaN/Infinity, 잘못된 시간·틱,
세 방식의 조건/시드/구간 불일치를 오류로 처리한다. 문자열 숫자나 문자열 true를 강제로 변환하지 않는다.
입력은 UTF-8(선택적 BOM)이며 최대 32MiB이다. 긴 주행 자료에는 별도 스트리밍/분할 설계가 필요하다.
origin과 condition_id는 입력의 선언이다. carla라고 적어도 실제 출처가 검증되는 것은 아니다.
같은 조건의 각 방식별 독립 폐루프 기록이 필요하며, 한 ego 궤적에서 요청만 바꾼 재생으로 우열을 판정하지 않는다.

## 실행

저장소 루트에서 bash scripts/check_driving_json.sh. ROS source와 colcon build는 필요 없다.
검사 18개 후 INPUT_JSON, EVALUATION_DIR, RESULT_DIR, DRIVING_JSON_CHECK_PASS가 나온다.
DATA_ORIGIN=synthetic, CLOSED_LOOP_PROVENANCE=NOT_VERIFIED는 이 합성 검사에서 정상이다.
평가 명령은 /usr/bin/python3 scripts/evaluate_driving_json.py 이며 --input에 입력 파일 경로를 전달한다.
--output-root로 보고서 저장 상위 폴더를 지정할 수 있다. 기존 보고서는 덮어쓰지 않는다.

## 결과물

- 검사 결과 폴더: summary.json(검사 결과), example_input.json(합성 입력 예제), evaluations/.
- EVALUATION_DIR의 summary.json: 계산 결과, 범위, 선언된 조건, 입력 SHA-256과 계산 코어/JSON 모듈 SHA-256.
- input_snapshot.json: 실제로 읽은 입력 바이트 사본. 입력 해시와 대조할 수 있다.
- metrics.csv: 출처·조건·시드·구간·도착 상태와 모든 계산 지표. null은 빈 칸이다.
- report.md: 요약 표. 미확인·해당 없음은 미확인으로 표시하며 0으로 채우지 않는다.

DRIVING_JSON_EVALUATION_COMPLETE는 파일 계산 완료이며 안전 목표 달성 판정이 아니다.
계산 모듈 해시는 그 두 파일의 추적용이며 전체 환경·제어기 버전 검증을 대신하지 않는다.
실제 bag 변환, 조건 설정 원본·출처 검증, F1·경계 속도·반복 실험·그래프는 후속 작업이다.
