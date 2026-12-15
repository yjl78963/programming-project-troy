> **2026-12-16 갱신:** 이 문서는 PR5 최초 버전의 기록이다. 현재 복귀 조건·보도/잘린 박스 한계·지연 분석·main 통합 판정은 [rules10/11 후속 수정](pr5_revision_20261216.md)을 우선한다. 연속25틱 조건은 현재 조건이 아니다.

# 12/15 Risk 보류·횡단 후 재출발 수정과 연구실 재시험

이용재 작업 브랜치 `feat/yongjae-response-yield-20261215`, 기준은 PR #4의 `c06f752`다. 팀원 최신 브랜치는 `feat/jaewon-final-scenarios`의 **26364db4aae83c1b961079517124103fc44d01be**이며 85cb880은 공통 선행본이다. 최종 발표12/17, main 통합 목표12/16. AGENTS.md는 로컬과 원격 main/팀원 브랜치에 없었으며 사용자가 직접 준12/14 협업 지침을 적용했다. 기존 작업본은 보존했다.

## 원인과 변경

- **래치 원인:** rules7 lap_rule CSV의 같은 tick/stamp에서2291~2292 보류,2293~2294 응답 복귀,2295 이후 보류를 확인했다.2293의 정상 응답은 recovery1/5여서 누락 예산을 지우지 않았고,2303/stamp70709808804에 count11로 영구 잠겼다. camera_ok=True, 누락0이었고 Fusion은 POSITION_UNCONFIRMED/DEPTH_SPREAD_TOO_LARGE, Risk는 NO_REQUEST:WAIT_OBJECTS였다. 원본 센서 내용이나 정확한 수신 지연은 CSV만으로 확정하지 않는다.
- **짧은 누락:** rules8 lap_b의19042~19044,19066~19068,19086~19088,19105~19107에서 UNLOCALIZED_DETECTIONS_WITHHELD 및 그 직후 검출 공백 보류를 확인했다. s348.399~348.889다. 정상 입력이21틱 이하로 이어져도 바로 재출발하면 반복 정지가 가능하다.
- **해결:** Fusion이 입력·헤더·TF·코어 검증과 deadline을 통과했으나 위치/속도를 확정하지 못한 경우에만 기존 fusion_status에 `observation_state=WITHHELD`를 붙인다. ObjectArray를 빈 배열로 만들지 않는다. 부분 ObjectArray를 실제 발행했다면 WITHHELD를 붙이지 않는다. Risk는 같은 map tick/stamp의 유효한 명시적 보류에 속도0 요청과 원래 사유를 발행한다. 기존 보행자/가림 기억과 충돌 emergency는 유지한다.
- **재출발:** 정지속도<=0.1m/s에서 정상 입력25틱 연속(20Hz에서1.25초)을 확인한다. 새 보류·불완전·중복/과거 tick은 정상 연속 확인을 쌓지 못한다.25는 위 실제 재발 사이 간격을 넘는 복귀 이력 조건이며 **기존 누락 grace10틱/.5초는 변경하지 않았다**. 장기 명시적 보류는 계속 정지한다. 센서 미수신·TF/헤더 오류·처리 deadline은 보류로 위장하지 않고 기존 손실/latch 경로를 따른다. 이미 잠긴 MRM/MRC는 운영자 리셋이 필요하다.
- **S2 별도 원인:** rules7 s2_norule_pr4의1200틱 기록에서는 held가ID1 하나이며 PR4가 다룬 옛ID1+새ID2 잔류와 달랐다. 횡단 후 신뢰 가능한 관측이 도로 밖lateral약3.36m인데 OBSERVED_OPPOSITE_SIDE와 NO_POSITIVE_CLEARANCE가 교대로 나타났다. 기존 코드는 작은 안쪽 방향 속도에도1초 해제 대기를 초기화한다. 추가 여유0.5m를 확보하고 |횡방향 속도|<=기존 clear_speed0.1이며 기존3초 horizon에도 통로 밖을 유지하는 경우를 함께 허용했다. 실제 위치를 쓰며 timeout/빈 검출로 위험을 지우지 않는다. raw velocity가 없어 이 실행의 모든 초기화 원인을 확정하거나 수정 후 성공을 주장하지 않는다. 기존 ID 이전·모호한 동일성 정지·다중 보행자·재진입 보호는 유지했다.
- 과거 ego가 RiskCoordinator를 새로 만들어 held 기억을 지우던 경로는 거부로 바꿨다. 시뮬레이터 시간을 되돌려 재실행할 때 노드 전체를 새로 시작해야 한다.

공동 영향은 [인터페이스 합의서](interface_agreement.md)의 추가 계약과, 김재원 담당 bridge의 **평가용 시각4개**다. pp_msgs/시나리오/검출기/차로 변경 정책은 바꾸지 않았다. bridge는 capture가 켜진 경우에만 센서대기 시작/끝과 발행 시작/끝을 기록한다. 결합 시험에서 계측 삽입 위치 한 곳이 차로 변경 호출과 겹쳤고, `sensor_wait_end_ns` 뒤의 기존 `_maybe_lane_change(stamp, frame)`를 모두 보존해 해결했다.

## 검증과 근거

[최종 요약](../results/team_fix_20261215/summary.json), [필수 검사](../results/team_fix_20261215/release_checks/validation.json), [보류 ROS](../results/team_fix_20261215/hold_release_ros.json), [규칙 경로](../results/team_fix_20261215/combined_rule_ros.json), [같은 tick 파이프라인](../results/team_fix_20261215/pipeline_ros_02.json), [공유 CSV 분석](../results/team_fix_20261215/supplied_analysis.json), [공유 산출물 해시 검증](../results/team_fix_20261215/artifact_verification.json).

- 별도 작업본8패키지 빌드34.9초, 결합본8패키지36.9초 성공.
- 최종 필수19검사, Python595건·기존 합성ROS36사례 PASS. release_checks의 파일별 소스SHA256과 현재 파일 일치 확인.
- 기본/presentation 및 결합본 rule_risk 경로 **각14사례 PASS**:16틱 보류 후 복귀, 장기 정지, 반복 짧은 보류, 실제lap_b 재발 간격 전체, 이동 중 복귀 금지, 보행자 동시 위험, 실제 응답 손실11틱의 래치 유지, Health·estop·충돌, 잘못된/상충 헤더, 과거/중복tick, 실제 Fusion 보류의 비어있지 않은 의미. 추가 실제 Fusion→Risk→Health/Zone→Supervisor16틱은 같은 stamp의 합성 센서로 연결했다. C3 추론/차량 운동 검증은 아니다.
- 기존 S2/S7 합성 ROS5사례에서 ID 유지/즉시 변경/미성숙ID 변경 후 해제·재출발, 두번째 보행자 재제동·Health latch 보존 PASS. 신규 코어 회귀에서 횡단 뒤 정지 보행자의 작은 속도 잡음, 가장자리 근처/실제 안쪽 이동 유지 확인.
- 팀원 check_rule_stop_core 전체 PASS. 센서 포인트로 차로 중앙 정지 물체·차량/아이 구분을 포함한다.
- 공유6실행의 CSV/이벤트/bridge receipt 해시를 각 summary와 대조했다. bag은 내려받지 않았고 새 원본 센서 재생 **0회**, 새 CARLA **0회**다. 이번 source와 관련 없는 기존 S6 각240틱 원본 재생은 PR4 근거로 재사용하며 새 수정의 재생으로 세지 않는다.
- 초기 harness의 byte enum/기본Risk 음수 입력/sim clock 설정 실패와 검증 도중 소스 변경 탐지 기록은 `/home/jaey/pp_notes/team_20261215` 및 로컬 checks_*에 보존했다. 최종 합격은 release_checks와 최종 명시 검사만 사용한다.

## 차로 중앙 장애물 지원 범위

기본 lidar_occluder_core는 가장자리 띠, C3는 person이므로 **기본 presentation 구성은 차로 중앙 정지차량/S8을 지원한다고 주장할 수 없다**. 팀원 최신 `rule_risk`의 `LaneObstacle`이 자차통로±1.2m LiDAR를 보고 장애물 속도cap/정지를 담당한다. lane_change는 이미 있는 팀원 기능이며 이번에 중복 구현하지 않았다. 결합 최종 시연은 `demo.launch.py`/`run_rule_capture.py`와 `rule_stops=true`, 노드의 `lane_obstacle=true`가 필수다. 실제 parameter dump에 이를 확인한다. `--rule-stops false`는 중앙 장애물 보호도 끄므로 S8/중앙정지차량 안전 구성으로 쓰지 않는다. 기본 구성은 기존 센서고장/보행자/가림 기능 비교 범위에 한정한다.

## 지연의 의미와 남은 병목

`perception_judgment_ns`는 같은 bridge PID의 monotonic으로 **현재 센서 발행 직전→동일tick 명령을 기다린 직후**다. DDS/직렬화/추론/Fusion/Risk/Supervisor와 대기를 포함하며 센서 대기와 제어 적용은 제외한다. 타임아웃으로 반환한 정지 명령도 포함될 수 있어 실제 Risk 응답 누락 수를 따로 봐야 한다. 전체processing은 world.tick 반환 후→센서대기→제어적용 끝이며 평가 JSON 저장·다음world.tick·realtime sleep은 제외한다. sim stamp는 사건 연결에만 사용한다.

| 제공된 수정 전 자료 | mean / p50 / p95 / max (ms) | >50ms | Risk 누락(시작 포함) |
|---|---|---|---|
| rules7 S2 PR4 |76.03 /77.43 /90.27 /109.19|95.75%|1/1200|
| rules7 S6 PR4 |63.91 /65.32 /83.56 /94.64|73.07%|1/932|
| rules8 lap_a |59.57 /58.21 /73.78 /87.49|95.75%|1/1904|
| rules8 lap_b |67.19 /60.07 /77.90 /837.63|97.15%|14/1964|

Risk terminal-status 수신 때 drain을 바로 호출해 다음10ms 타이머를 기다릴 필요를 줄였다. 실제 전체 지연 감소량은 미측정이다. 검출기가 병목이라고 가정하거나 모델·frame skip·안전 gate를 바꾸지 않았다. 새 계측은 sensor_wait, publish_conversion_visibility, after_publish_to_command, control_apply를 분리한다. 기존 opt-in stage span으로 detector/Fusion/Risk/Supervisor wall/threadCPU를 함께 본다. 발행 구간은 메시지 변환과 visibility 작업도 포함하며 DDS 단독 시간은 아니다. 중첩/병렬 시간을 더하지 않는다. 단계 분해/역전시각 거부를 합성 receipt로 검사했다. **전체50ms 달성은 미확인**이며 새 동일 조건 before/after 수집이 필요하다.

## 통합 순서·리뷰

main은ebb0d8f, 이용재 선행본85cb880, PR4 c06f752, 팀원26364db를 확인했다. 권장 순서: 선행본85cb880을 main에 리뷰 통합→PR4→이번 후속→팀원 최신. PR4의 현재 base는 선행 feature이므로 main 변경 후 base를 리뷰어가 정리한다. 이번 PR은 PR4 head를 base로 한 누적 후속이며 어느 브랜치도 자동 병합하지 않는다. 팀원 브랜치가 먼저 합쳐지면 같은 평가 계측 삽입 위치 한 곳을 위 방식으로 해결한다. 결합 시험용 로컬 merge71fbf17은 PR4+팀원본이며 이번 수정이 별도 적용되어 있다. 실제 시험 폴더와 소스 해시는 결과 요약 참조.

연구실 설치·재수집은 [12/15 실행 안내](lab_team_fix_20261215.md)를 따른다. 수집exit0/review완료를 시나리오 합격으로 바꾸지 않는다. 새 batch와 출력경로를 쓰며 큰 bag·영상·모델·로그는 pp_share/pp_runs/integ 아래에 둔다.

최종 검사 원본 전체는 `/home/jaey/pp_notes/team_20261215/release_checks_full`에 보존했다. Git에는 원래 validation/source hashes·작은 로그·관측 배열을 제외한 ROS 요약과 원본SHA만 넣었다.
