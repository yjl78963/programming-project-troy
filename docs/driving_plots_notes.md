# D9-5 주행 평가 그래프 출력

## 범위

노트북 화면에서 D9-4 JSON 검사 18개와 DRIVING_JSON_CHECK_PASS 확인.
이번에는 저장된 평가 보고서를 검증한 뒤 PNG·SVG 그래프를 만든다.
합성 예제에는 SYNTHETIC EXAMPLE - NOT ALGORITHM PERFORMANCE를 그림에 표시한다.
실제 CARLA 자료·차량 제동·세 알고리즘의 우열·목표 달성을 검증하지 않는다.

## 실행 위치와 준비

터미널 A에서 ~/programming-project-troy. ROS source와 colcon build는 필요 없다.
/usr/bin/python3에서 matplotlib을 import할 수 있어야 한다.
없으면 Ubuntu에서 sudo apt-get update 후 sudo apt-get install -y python3-matplotlib.
GUI 없이도 파일 생성이 가능하며 그림에는 기본 폰트로 읽을 수 있는 영어 표기를 사용한다.
Proposed=제안 방식, AEB=반응형 AEB, Fixed slow=고정 서행.

## 검사 및 자동 선택

bash scripts/check_driving_plots.sh를 실행한다. 새 검사 10개를 수행한 뒤 실제 직전 보고서로 그래프를 만든다.
PP_NOTES_DIR 또는 기본 ~/pp_notes/day9에서 driving_json_*/evaluations/driving_report_*/summary.json 중
수정 시각이 가장 최근인 것을 선택한다. 최신 보고서가 잘못됐으면 오류로 멈추며 과거 통과 보고서로 바꾸지 않는다.
--report-dir에 EVALUATION_DIR 경로를 지정해 직접 선택할 수도 있다.

## 일관성 검사

- 보고서 status, schema_version, 단위를 확인한다.
- 보고서에 기록된 계산 코어/JSON 모듈 해시와 현재 파일 해시를 비교한다.
- input_snapshot.json을 기존 JSON 평가기로 다시 계산한다.
- 원본 사본 SHA-256과 재계산한 수치를 보고서와 비교한다. null과 0/false를 구분한다.
- 해시 일치는 일관성 확인이며 실제 자료 출처나 독립 폐루프 실행을 증명하지 않는다.

REPORT_SOURCE_VERSION_MISMATCH라면 보고서를 만든 계산 코드 버전과 현재 버전이 다르다.
evaluate_driving_json.py로 input_snapshot.json을 다시 평가한 뒤 새 보고서를 사용한다.
INPUT_SNAPSHOT_HASH_MISMATCH/REPORT_METRICS_MISMATCH라면 출력을 공유하고 원본/버전을 먼저 확인한다.
NO_DRIVING_JSON_REPORT라면 직전 check_driving_json.sh 결과 위치를 확인한다.

## 그림과 결과

통과 시간(s), 충돌 이벤트 레코드 수, 정지 여유(m), AEB 대비 시간 증가율(%),
샘플 최대 감속(m/s²), 최대 절대 jerk(m/s³), 선언된 처리 시간 평균·p95(ms)를 그린다.
값이 null이면 막대를 그리지 않고 UNKNOWN을 표시한다. 0은 확인된 숫자 0으로 따로 표시한다.
음수 여유·시간 증가율도 보존한다. 샘플 사이 연속 운동의 극값이나 반복 실험 통계를 보장하지 않는다.

- comparison.png: 바로 확인할 그림.
- comparison.svg: 확대하거나 문서에 넣을 벡터 그림.
- plot_summary.json: 출처·해시·Matplotlib 버전·그린 값·UNKNOWN 목록.
- source_summary.json, input_snapshot.json: 사용한 보고서와 입력 사본.

PLOT_DIR는 그림 폴더, RESULT_DIR는 새 검사 보고서 폴더다.
DRIVING_PLOTS_CHECK_PASS까지 확인한다. DATA_ORIGIN=synthetic와 CLOSED_LOOP_PROVENANCE=NOT_VERIFIED는 정상 안내다.
실제 bag 변환, 조건 설정/출처 확인, 폐루프 주행 실험, F1·경계 속도·반복 통계는 후속 작업이다.
