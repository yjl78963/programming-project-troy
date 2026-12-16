# 최신 결과와 새 기능을 검토할 기준

## 이미 들어온 것

11/10 17:58·18:27 KST 댓글의 **control bf12c9e + trial 4bd1995, 11개 결과**를 받았다. 이는 팀원 보고이며 원본 CSV/영상의 독립 감사와 구분한다. 이전 6229322/최초 grace 결과표는 발표 비교 기준으로 쓰지 않는다. [정리 표](REPORTED_RESULTS_20261110_CAP.csv)와 [원문 근거](TEAM_REPORTED_RESULTS.json)를 따른다.

- S1 최고 29.42km/h, Town10 최고 29.61km/h, 보고된 스쿨존 30 초과는 0틱이다. 이전 30.6 초과 문구는 수정 전 설명으로만 남긴다.
- 최소 거리는 **자차 원점과 보이는 보행자 중심의 GT 2D 거리**다. 범퍼 간격·자차 전면 정지 여유·안전 여유로 변환하지 않는다.
- Town10 S2 제안은 실제 PEDESTRIAN_YIELD 정지로 보고됐다. R1/R2는 여전히 11틱 입력 누락 latch 정지이며 다음 판단도 양보였다는 점을 나눈다.
- AEB 14m는 차량 정지 tick 721163 후 아이 접촉 tick 721166으로 충돌 이벤트가 보고됐다. 이를 차량이 전진하며 충돌한 이전 grace 실행과 섞지 않는다. 누락 원인 tilt는 아직 확인 대상이다.

## 새 크리프·LiDAR 결과를 받으면

1. 설치 manifest가 새 trial 37bd81f인지 확인한다. control은 controller 수정이 포함된 bf12c9e를 기준으로 하고, 원래 보호된 네 파일은 동일해야 한다.
2. 먼저 map + creep로 S3/S2를 확인한다. occlusion_creep 이외의 model/conf(.7), controller(own), seed(1), half/락스텝/0.1배속 조건을 유지한다.
3. 같은 결과를 보존한 뒤 source만 lidar로 변경한다. 후보의 s_start/s_end/lateral_gap을 지도 후보와 같은 tick에서 대조한다. 지도 기반 도로 폭·평지 가정은 남아 있다는 점을 기록한다.
4. 최초 5틱 이력·시각 불연속·잘못된 TF/cloud 동안 가림 없음으로 바뀌지 않는지, 보행자 양보가 creep보다 우선하는지 확인한다.
5. actual ego/control/cmd와 영상으로 크리프 진행·재출발·정지를 판정한다. target 1.0만으로 물리적 추종 성공을 선언하지 않는다.
6. AEB 원인 분석 summary는 model 거부 tick과 q/yaw가 실제 짝지어졌는지 확인한다. WITHIN_LIMITS/미기록이면 원인을 확정하지 않는다.

## 받아야 할 자료

설치 installation.json, 새 검사 HTML/summary/로그, 전체 실행 명령, scenario/model 해시, CSV·영상과 마감된 진단 bag 전체(metadata.yaml/모든 db3 또는 mcap)를 보존한다. LiDAR 후보 검증에는 /planning/occluder_status와 지도 후보/TF/필요한 LiDAR 원본이 필요하다. 기존 전체 녹화에 원본이 있으면 중복 기록을 줄일 수 있다.

RESULTS.csv의 새 행은 아직 PENDING_NEW_TRIAL이다. 미리 넣은 값은 기준 조건이므로 실제 실행과 설치 기록으로 확인한다. 과거 보고 11개를 새 크리프·센서 결과로 재사용하지 않는다. 영상·충돌 이벤트 기록이 불완전하면 빈 칸을 0/성공으로 채우지 않는다. 실제 원본 형식을 확인한 뒤 기존 driving JSON 평가/그래프 도구를 사용한다.
