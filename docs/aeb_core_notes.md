# D9-1 반응형 AEB 계산 코어

## 출발 상태와 목표

사용자가 D8-3 DETECTION_BAG_CHECK_PASS와 테스트 15개 통과 화면을 제공했다.
다음은 이용재 담당 비교 실험용 AEB baseline의 계산 코어다. D9은 작업 묶음 번호다.
AEB는 관측한 보행자와의 TTC가 문턱 이하일 때 0m/s·emergency=true를 요청한다.
현재 단계는 순수 Python 계산과 기존 Supervisor 선택 함수의 연결 검사다. ROS 노드 등록은 다음 단계다.
기존 노드·메시지·패키지 설정·평가기·합성 bag은 변경하지 않는다.

## 입력·출력과 단위

| 항목 | 의미 |
|---|---|
| Person.track_id | 같은 관측 객체의 추적 ID |
| x,y | 현재 base_link 축의 보행자 bottom center 위치 m. x 전방, y 좌측 |
| relative_vx,relative_vy | 같은 축의 보행자-자차 상대속도 m/s. 다가오는 정지 보행자는 relative_vx<0 |
| observed,reliable | 현재 관측 여부와 위치·속도 품질 확인 여부 |
| speed_limit | 상위 구역 제한 속도 m/s |
| min_ttc | 차량과 보행자 확장 외곽의 최초 동시 겹침까지 s. 없으면 None, 이미 겹치면 0 |
| speed,emergency | 허용 최대 속도와 최대 제동 요청. 불확정 요청은 speed=None |
| source | 합의된 aeb_baseline 문자열 |

map 위치와 map 절대속도를 그대로 입력하지 않는다. frame_id=base_link를 명시해야 한다.
다음 ROS 연결부에서 Ego pose로 좌표를 회전하고 자차 속도를 빼며 동일 tick·stamp·품질·기한을 확인해야 한다.
현재 Object.msg의 velocity는 map 절대속도이고 distance는 스칼라 거리이므로 이것만으로 TTC를 대신 계산하지 않는다.
GT·지도 가림·숨은 보행자·법규 정보는 코어 입력에 없다. person만 대상으로 하는 직선·등속 상대운동 모델이다.
회전 중 동역학·높이 차이·도로 곡률·미관측 보행자에 대한 성능은 검증하지 않는다.

## 계산 정의와 제안값

차량 외곽을 front_offset/rear_offset/ego_half_width로 놓고 보행자 반경과 여유로 확장한다.
x축과 y축의 점유 시간 구간이 함께 겹치는 최초 시간을 TTC로 사용한다.
따라서 종방향 거리만 가까워도 측면 점유 시각이 맞지 않으면 TTC 충돌로 처리하지 않는다.
제안값은 TTC 문턱 1.5s, 전방/후방 길이 각 2m, 차량 반폭 1m, 보행자 반경 0.3m, 측면 여유 0.2m다.
치수는 실측값이 아니고 문턱도 실험 확정값이 아니다. 실제 비교 전에 양 방식의 차량·보행자 기하와 조건을 맞춰야 한다.
TTC 문턱·구간 경계의 1e-12 수준 수치 오차는 제동 방향으로 취급한다.
TTC가 문턱보다 크면 선제 감속하지 않고 구역 제한을 그대로 요청한다. 숨은 보행자 예측은 하지 않는다.

## 미수신·불확실성·선택

정상 people=[]는 관측 결과 0명이며 제한 속도 요청을 만들 수 있다.
people=None, 미확정 속도, 품질 미확인, 잘못된 좌표·수치 등은 정상 빈 관측으로 바꾸지 않는다.
확인된 긴급 TTC가 없고 입력이 불완전하면 request_ready=false, speed=None이다.
일부 객체가 불확실해도 다른 확인된 객체가 긴급하면 즉시 0m/s·emergency=true, inputs_complete=false로 표시한다.
중복 ID도 입력 불완전으로 표시하며, 확인된 긴급 제동 근거를 입력 순서 때문에 버리지 않는다.
입력 배열은 현재 추적 설정에 맞춰 최대 64명으로 제한한다.
ROS 연결부는 request_ready=false일 때 정상 속도 요청을 발행하지 않아야 한다. Supervisor 기한 처리와 ROS 시험은 다음 단계다.
method=aeb는 zone+aeb_baseline+health, proposed는 zone+risk+health를 사용한다.
이번 테스트는 기존 선택 함수에서 두 방식의 요청이 섞이지 않는지도 확인한다.

## 실행과 결과

저장소 루트에서 bash scripts/check_aeb_core.sh를 실행한다. ROS·GPU·CARLA·실제 bag은 필요 없다.
25개 테스트로 TTC 경계·교차 시각·접근/이탈·현재 겹침·불확실성·선택 분리를 확인한다.
손계산 예제는 보행자 x=7.3m, relative_vx=-5m/s, 확장 전방 2.3m로 TTC=(7.3-2.3)/5=1s다.
결과는 ~/pp_notes/day9/aeb_core_<임의문자>/summary.json, 검사 로그는 상위 day9 폴더에 남긴다.
완료 표시는 AEB_CORE_CHECK_PASS다. 제동 요청 계산 통과이며 차량 정지 거리·충돌 회피·20Hz 성능을 뜻하지 않는다.
