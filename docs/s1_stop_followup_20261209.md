# S1 LiDAR 정지 후속 — 2026-12-09

사용자 요청으로 4순위 S2/S7의 김재원 CARLA 확인을 보류하고 5순위 S1을 진행했다. 이용재 컴퓨터에서는 CARLA를 실행하지 않는다. 이 작업의 상태는 **로컬 수정·진단/분석 준비**, 실제 S1 정지 원인과 폐루프 완주 판정은 미확인이다.

## 확인한 근거

- 기준 저장소 /home/jaey/programming-project-troy-final-20261130, 브랜치 feat/yongjae-final-validation-20261130, HEAD 726d065903ed53784b4b62f7d2924f071dd297cd. 이전 미커밋 작업 보존. 커밋·push·PR 댓글·팀 메시지 발송 없음.
- 과거 share_20261111_csv.tar.gz의 closed_s1_prop_cb1.csv를 재분석했다. 689틱, tick3959..4647. tick4460/s202.19m에서 Zone LIDAR_CORRIDOR_BLOCKED가 시작되고, tick4518/s212.26m에서 속도0.010m/s. 차단178틱 중 target 기록177틱 모두 Zone0이다. 마지막 target 누락을 이전 값으로 채우지 않았다.
- 학교구역175틱, 최고29.4192km/h, 30km/h 초과0틱. 건강상태 모두 정상, latch사유 없음. 이 결과는 과거 실행의 표본 결과다.
- CSV에는 같은 실행의 cloud/TF/route/후보 형상이 없고 route_finished 이벤트도 없다. 실제 구조물·차량 차단인지 투영/군집 문제인지, 정상 경로 종료인지는 확정할 수 없다. results/s1_finish_20261209/original_s1_audit.json 참조.

## 수정한 내용과 범위

1. lidar_occluder_core.project_points의 내부 꼭짓점 연장을 수정했다. 예: 경로 (0,0)→(10,0)→(10,10), 점(11,-1)의 s가11m였으나 차량·Risk와 같은10m로 계산한다. 경로 시작 이전/끝 이후의 연장은 유지한다. 거리 비교는 유한 선분으로 수행하며 기존 횡방향 정의를 유지한다. 이 오류의 재현은 과거 S1 정지 원인의 입증이 아니다.
2. lidar_zone_trial의 기존 진단에 실제 map/route 길이, ego_route_s, 경로 끝까지 부호 있는 거리, 확정 후보 기준 tick/경과 tick, 실제 Zone 요청 사유를 추가했다. configured route.length를 실제 경로 길이라고 가정하지 않는다. 후보 재사용·장애물 정지·UNKNOWN_STOP 정책은 유지한다.
3. evaluate_final_carla_capture가 실제 Zone SpeedRequest와 ZoneInfo의 개수/사유/속도/후보를 CSV에 보존한다. 누락/중복은 별도 기록하고 후보나 요청을 이전 틱에서 가져오지 않는다.
4. analyze_s1_stop.py는 같은 run_id와 CSV/이벤트/시나리오 해시를 확인하고, 학교구역 표본 속도, 구역 이탈 후 가속, 차단/UNKNOWN 구간, 최초 정지 문맥, 후보ID와 재사용 진단을 모은다. COMPUTE_COMPLETED를 두 번째 발행으로 세지 않는다. 실제 장애물 여부·투영 원인·시나리오 PASS는 자동 생성하지 않는다.
5. scenarios/s1_school_entry_r2.yaml은 origin/feat/jaewon-control의 ef5a29c7d65f34c6b2ca56e3decba2bac043d9ed에서 원본 바이트 그대로 가져왔다. Town01 R2, 학교100..170m/8.33m/s, 경로설정215m. 실제 수집은 lane_width4.0으로 한다.

## 검증

- LiDAR 단위·회귀37개 PASS. 임의300점의 독립 유한 선분 기준, 회전/이동, 양 끝 연장, 경로 끝 너머 실제 corridor 후보 유지 포함.
- S1 분석8개 PASS. 불완전 학교구역/누락·중복 요청/늦은 계산 진단/이벤트 시각 불일치/다른 실행ID·변조 CSV 확인 포함.
- 실제 CDR bag 수집·평가 회귀18개 PASS. Zone 누락/중복과 실제 후보 필드 추출을 추가 확인했다.
- 실제 ROS 합성 입력 S1 4건과 기존 Zone deadline6건(벡터 XYZ 검사 포함)이 PASS했다. CARLA 차량 운동·실제 센서 인식률 시험이 아니다. 최종 결과는 ros_final.json / zone_deadline_ros_final.json / validation.json에 남긴다.
- 공통 LiDAR 코드에 보관된 S3 원본830틱을 재생했다. 초회 후보ID/형상 유지와 매 틱 발행을 확인했으나 계산1틱52.79ms로50ms 기준 실패했다. 이 결과를 보존하고 불필요한 배열 복사를 제거한 뒤 같은 원본을 재검사했다. 최종 후보 형상/ID와 매 틱1회 발행, 원본 입력 재생 검사는 PASS했다. 계산은830틱 중3틱이50ms를 초과해 최대58.001ms/p9529.745ms로 성능 기준 FAIL, 발행 지연은 최대29.161ms/p9526.610ms로50ms 이내였다. 성능 기준은 미해결로 남기며 합격으로 바꾸지 않는다. 결과와 한계는 validation.json 및 두 original_s3_replay 요약을 참조한다. 과거 ego 궤적을 고정한 헤더 동기 재생이며 최신 CARLA 폐루프나 원래 DDS 도착 지연을 재현한 시험이 아니다.

## 추후 실제 S1 확인 시 필요한 자료

현재 팀원 CARLA 확인은 보류한다. 재개 시 새 소스로 S1을 수집하고 실제 /ego/lidar/points, /tf, /tf_static, /ego/state, /map/route, /map/zones, ZoneInfo, /planning/occluder_status, /planning/speed_requests, /sim/events와 영상을 함께 보관한다. 기존 수집기 TOPICS에 포함되어 있다.

학교 진입 전30km/h 감속·구역 안 속도·이탈 후 가속을 확인하고, s202m 부근 후보가 생기면 원본 포인트를 같은 TF/경로로 대조한다. 경로 끝의 장애물 또는 UNKNOWN을 무시해 완주시키지 않는다. 완료는 실제 route_finished, 구간 속도, 후보 원인, 충돌 이벤트/누락을 검토한 뒤 판정한다.

다음 예정은 6순위 F1/S5/S6/R1/R2 통합 항목의 로컬 준비다. S3 완료 판정과 S2/S7 실제 CARLA 확인은 계속 보류 상태다.
