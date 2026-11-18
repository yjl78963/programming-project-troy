# P05 실제 계측 출처 확인 — 2026-11-18

Fusion 최적화 커밋 `523562e` 뒤 저장된 순서에 따라 P05 자료 연결 가능성을 확인했다. `results/closeout_20261118/evaluation_provenance_audit.json`에 로컬 S2 bag3개 metadata·원본 설정의 해시/토픽 목록 및 현재 소스 근거를 저장했다. 원본 MCAP 재생이나 새 주행 평가를 한 것은 아니다.

현재 자료만으로 front_clearance_m과 전체 pipeline processing_ns를 채울 수 없다. 현재 EgoState는 base_link의 pose/kinematics이며 ego bbox의 local pose와 extents를 포함하지 않는다. 현재 bridge의 GT ActorArray는 ego를 제외하며, 보행자 size만으로 자차 전면 외곽을 만들 수 없다. bridge 내부 ego_half_len이나 기본 차량 blueprint를 실제 기록의 geometry 영수증으로 바꾸어 쓰지 않는다. 기록 당시 source revision은 로컬에 없어 현재 Actor wire가 과거 bag과 같다는 가정도 하지 않았다.

현재 알려진 로컬 bag3개는 11/03 d25m/d8m/F1의 S2 자료다. 필요한 11/11 closed_s2_d14_aeb_replay_det와 다른 run이다. 해당3개 metadata에 별도의 geometry/processing 프로파일 토픽은 없고, meta.yaml에도 실제 ego bbox 및 동일 프로세스 monotonic 구간은 없다. 토픽 이름만으로 원문 내용을 독립 검증했다고 간주하지 않는다. S1 CSV의 latency_ms가 관측 callback 간 시간차라는 기존 원본 감사도 재사용했다.

Fusion 측정 결과는 final drain의 부분 비용이다. 같은 주행의 ego→판단→제어 전체 처리 기간으로 평가기에 넣지 않는다. 평가기는 두 지표 UNKNOWN을 유지하며 기존18/19건 통과 결과는 해당 코드가 바뀌지 않아 재사용한다.

연결에 필요한 자료:

- 동일 run/session/tick/stamp와 원본 해시, ego bbox local transform/extents와 보행자 world bbox corners 또는 그와 동등하게 검증된 geometry. 차량 전면~보행자 외곽 정의와 좌표/단위도 필요하다.
- 각 틱의 같은 프로세스·같은 monotonic 시계에서 잰 start/end ns, 처리 구간 이름과 시작/종료 경계, run/session/tick/stamp 및 소스 해시. DDS/검출 포함 여부와 누락·기한초과도 기록한다.
- P01 검증에는 closed_s2_d14_aeb_replay_det 원본 폴더 또는 Drive archive가 필요하다. Drive ID는 이전 기록의 `1zuvG8QgxaULVG-SWOR3BlE1xH0YKXv2M`이며, 이전 rclone invalid_grant/256MiB 다운로드 제한을 새로 확인한 것으로 기록하지 않는다.

다음 단계는 제공된 같은 실행의 geometry/clock 자료를 해시·tick/stamp로 대조한 뒤 평가기에 연결하는 것이다. 자료를 받기 전에는 중심 거리·bbox 기본값·관측 지연으로 값을 채우지 않는다. P02 CARLA 격자, S1 센서 원인, S7/곡선/cleared와 wire 합의도 기존 대기 조건을 유지한다. 팀원 메시지나 PR 댓글은 발송하지 않았다.
