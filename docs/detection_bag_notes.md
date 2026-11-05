# D8-3 ROS 메시지·bag 평가 연결

## 목적과 범위

사용자가 D8-2 DETECTION_METRICS_CORE_CHECK_PASS와 테스트 20개 통과를 보고했다.
이번에는 EgoState·ActorArray·Detection2DArray를 계산 코어의 Frame·Truth·Prediction으로 변환한다.
평가 전용 합성 sqlite3 bag으로 ROS 직렬화·파일 읽기·동일 틱 대응·집계를 검증한다.
새 bag에는 실제 영상이나 모델 추론이 없다. 기존 D7 센서 bag과 원본 결과를 수정하지 않는다.
GT는 파일의 평가 입력으로만 읽는다. ROS 노드·제어 발행·YOLO 추론은 실행하지 않는다.

## 입력 규칙

| 토픽 | 메시지·좌표계 | 역할 |
|---|---|---|
| /ego/state | pp_msgs/EgoState, map | 평가할 프레임과 자차 기준점 |
| /sim/gt/actors | pp_msgs/ActorArray, map | walker 정답 ID·가시 박스·가시 픽셀 |
| /perception/detections | pp_msgs/Detection2DArray, camera_front_optical | 기록된 person 검출 |

배열은 같은 tick·header.stamp로 대응한다. GT 또는 검출이 먼저 기록돼도 처리한다.
Ego는 필수다. GT·검출 미수신은 None, 정상 빈 배열은 ()로 유지한다.
GT 또는 검출 누락이면 incomplete와 metrics=null이다. 중복 틱·좌표·시각 불일치·완전 검사에서 Ego 없는 배열은 오류다.
한 bag은 한 세션을 대상으로 한다. 틱·시각 역행은 나눠서 평가해야 한다.
GT Actor의 walker만 정답으로 변환한다. 거리 m는 지도 XY 평면의 자차 기준점→Actor bottom center 거리다.
이는 차량 전면 여유 거리·센서 원점 거리·3차원 거리가 아니다. bbox는 영상 px, 시각은 ns다.

## GT 가시성 확인

Actor.visible_pixels=0은 완전 가림과 GT 가시성 카메라 OFF를 구분하지 못한다.
GT 토픽이 있다는 이유만으로 가시성 정답이 정상이라고 판단하지 않는다.
evaluate_bag의 visibility_confirmed 기본값은 False이며 미확인 상태에서는 지표를 확정하지 않는다.
실제 사용자는 팀원의 녹화 조건·가시성 생성 증거를 확인한 경우에만 --visibility-confirmed를 지정한다.
이 옵션은 가시성을 자동 검증하거나 데이터 출처를 증명하는 기능이 아니다.

## 노트북 실행

저장소 루트에서 bash scripts/check_detection_bag.sh를 실행한다.
인자가 없으면 테스트 15개를 실행하고 새 결과 폴더에 합성 평가 bag들을 만든다.
정상 완료는 DETECTION_BAG_CHECK_PASS다. 예제 TP=3 FP=3 FN=2, recall=0.6은 손계산값이다.
결과는 ~/pp_notes/day8/detection_bag_<임의문자>/summary.json, frames.csv와 test_bags/다.
test_bags/에는 의도적으로 누락·중복된 검사 bag도 있다. positive만 정상 예제이며 센서 원시자료 인수용 bag이 아니다.

인자가 있으면 scripts/evaluate_detection_bag.py가 실행된다. --bag에는 전달받은 평가 bag 폴더를 지정한다.
확인 조건이 부족하면 DETECTION_BAG_EVALUATION_INCOMPLETE와 CHECK 이유를 남긴다.
입력이 갖춰져 집계가 끝나면 DETECTION_BAG_EVALUATION_COMPLETE다. 계산 완료가 목표 성능 달성은 아니다.
MCAP 플러그인과 실제 자료는 별도 확인이 필요하다. 이번에는 sqlite3만 검증했다.
출처는 기본 unverified이고 합성 sidecar가 있을 때만 합성 선언으로 표시한다.
기존 IoU·confidence·가시 픽셀·거리 제안은 docs/detection_metrics_core_notes.md를 따른다.
