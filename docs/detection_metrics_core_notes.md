# D8-2 보행자 검출 평가 계산기

## 출발 상태와 이번 범위

사용자가 BAG_AUDIT_TOOL_CHECK_PASS와 BAG_INPUT_AUDIT_PASS, Ego 21틱 화면을 제공했다.
이는 합성 bag의 입력 형식 점검이다. 실제 CARLA 자료·정답 인계와 모델 성능 평가는 아직 미확인이다.
자료를 기다리는 동안 이용재 담당 지표 분석의 계산 코어를 구현한다.
기존 scripts/eval_detector.py는 첫 walker만 평가하고 사람이 없는 프레임을 건너뛴다.
이번 코어는 모든 정답 보행자와 person 검출을 일대일 대응하고 객체·프레임 단위로 집계한다.
기존 평가기·제어 노드·메시지·setup.py·package.xml은 변경하지 않는다.
src/pp_eval/pp_eval/detection_metrics_core.py를 소스 경로에서 불러오는 순수 Python 단계다.
bag 변환기·ROS 실행 등록·YOLO 추론·학습은 이번 범위에 포함하지 않는다.

## 용어와 제안 지표 정의

| 항목 | 뜻 |
|---|---|
| TP | 평가 대상 정답 보행자와 연결된 검출 |
| FP | 정답과 연결되지 않은 person 검출. 중복·배경 검출 포함 |
| FN | 평가 대상 정답 보행자 중 연결된 검출이 없는 것 |
| Precision | TP/(TP+FP). 검출이 얼마나 정확한지 |
| Recall | TP/(TP+FN). 대상 보행자를 얼마나 찾았는지 |
| F1 | 2TP/(2TP+FP+FN) |
| IoU | 두 박스가 겹치는 면적 / 두 박스의 합집합 면적 |

현재 기본값은 제안이다: IoU>=0.5, confidence>=0.25, GT 거리<=30m, 가시 픽셀>=40.
이전 평가기의 IoU>=0.3 또는 GT 덮임>=0.5 규칙과 다르므로 기존 수치와 직접 비교하지 않는다.
GT ID는 객체마다 구분하고 한 프레임에서 중복을 허용하지 않는다. 검출 하나를 여러 GT에 쓰지 않는다.
가능한 일대일 대응 수가 최대가 되도록 매칭한다. 동률 후보는 IoU·GT ID 순서로 탐색한다.
이는 COCO AP/mAP 계산법이 아니며, 합성 검사 성공이 README의 재현율 목표 달성을 뜻하지 않는다.

## 평가 범위·누락·단위

person만 집계한다. bbox는 영상 픽셀의 [xmin,ymin,xmax,ymax], score는 0~1이다.
distance_m는 GT에서 제공한 미터 거리이며 센서 추정 오차가 아니다. stamp_ns는 시뮬레이션 시각 ns다.
visible_pixels는 GT 가시 픽셀 수다. ROS Actor의 walker를 Truth로 변환하는 연결부는 이후 구현한다.
평가 범위의 GT를 먼저 매칭한다. 남은 검출이 가시성이 있으나 범위·픽셀 조건 밖인 GT와 IoU 문턱 이상 겹치면 ignored_predictions로 분리한다.
완전 비가시 GT에는 매칭 영역을 가정하지 않는다. 다른 남은 검출은 FP다.
사람 없는 정상 GT=[] 프레임도 집계한다. 이때 검출이 있으면 FP다.
정상 검출=[]이면 대상 GT는 FN이다. 미수신 None은 빈 배열로 바꾸지 않는다.
GT 또는 검출 미수신 프레임은 별도 coverage로 세고 전체 status=incomplete, metrics=null로 둔다.
이때 counts_on_complete_frames는 수신 완료 프레임만의 임시 집계이며 전체 성능으로 보고하지 않는다.
분모가 0인 지표는 null이다. 0%나 100%라고 임의로 채우지 않는다.
동일 ID를 여러 프레임에서 관측한 객체·프레임 단위 micro 집계이며 고유 사람 수 기준 재현율과 구분한다.
객체별 첫 검출 거리·틱·시뮬레이션 지연도 기록한다. 불완전 입력이면 첫 검출 요약도 null이다.
한 프레임의 GT·검출은 각각 최대 256개다. 잘못된 박스·NaN·역행 시각은 오류로 처리한다.

## 실행과 기대 결과

저장소 루트에서 bash scripts/check_detection_metrics.sh를 실행한다. ROS·GPU·CARLA·실제 bag은 필요 없다.
20개 테스트로 다중 GT, 중복 검출, 배경 FP, 빈 배열·미수신, 경계, 일대일 매칭, 첫 검출, 잘못된 입력을 검사한다.
손으로 센 5프레임 예제는 TP=3, FP=3, FN=2, ignored_predictions=1이다.
Precision=0.5, Recall=0.6, F1=6/11이다. 이 숫자는 예제 계산값이며 학습 모델의 성능이 아니다.
결과는 ~/pp_notes/day8/detection_metrics_<임의문자>/summary.json과 frames.csv에 남긴다.
완료 표시는 DETECTION_METRICS_CORE_CHECK_PASS다. 자료 인계 요청서는 docs/sensor_data_handoff.md를 사용한다.
