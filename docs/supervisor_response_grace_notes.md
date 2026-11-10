# Supervisor 일시 응답 누락 시험 — 2026-11-09 KST

**11/10 저녁:** 4bd1995의 실제 복귀/11번째 latch가 팀원에게서 보고됐다. control bf12c9e의 11개 결과와 새 크리프/LiDAR 요청은 [최신 공유 자료](../shared/presentation_2026-11-12/README.md)로 반영했다. 반복 짧은 누락(D) 정책 변경은 발표 뒤다.

**11/10 사용자 결과:** ROS 20/20 PASS, HTML/JSON 및 소스 20개 해시 검증을 완료했다. [확인 기록](results/supervisor_response_grace_user_report_2026-11-10.json). 다음 실행은 사용자가 확인한 **팀원의 기존 통합 환경**에서 수행하며 [전달 자료](handoffs/response_grace_2026-11-10/README.md)를 따른다.

[최신 PR 실험 보고](https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6741816946)의 발표 전 최우선 A 대응이다. 팀원은 AEB yaw 수정 후 출발 성공을 보고했다. 반면 S2 제안 방식 정지는 첫 관측 Fusion 보류 → risk 요청 누락 → 영구 INPUT_MISSING latch였고, PEDESTRIAN_YIELD 성능으로 해석할 수 없다고 정정했다. S3도 배경 오검출 한 번으로 고정됐다. 원시 CSV/영상은 아직 직접 감사하지 않았다.

## 정책과 적용 범위

`ResponseGraceSupervisor`는 명시적으로 선택하는 추가 시험 노드다. 기본 Supervisor·코어·상태 머신·시작 준비와 기본 실행 정책은 보존한다. 전체 실행에서 `response_grace:=true`를 지정해야 선택된다. 정식 인터페이스 합의를 자동 변경하지 않는다.

- RUNNING 이후 선택 방식의 **risk 또는 aeb_baseline만 누락**된 경우 기존 reply_timeout(기본 wall 0.8초)을 기다린 뒤 해당 틱에 목표 속도 0·emergency=true를 발행한다. 누락을 빈 객체/안전한 도로로 바꾸지 않는다.
- 20Hz에서 연속 10개 누락 틱까지 일시 정지하며 11번째는 기존 지속 latch로 전환한다. 시뮬레이션 0.5초 한계도 함께 적용한다. 0.1배속 실행의 wall 시간과 구분한다.
- 새로운 연속 틱의 정상 응답은 누적을 지우고 그 응답의 판단을 따른다. 복구 응답이 TTC/보행자 급정지이면 계속 0·emergency=true다. 늦은 동일 틱 응답과 중복 Ego는 해제나 카운터 증가에 쓰지 않는다.
- header/tick 불일치, 실제 역주행, 시각 역행/정지, 누락 중 틱 건너뜀/0.25초 초과 sim 간격은 복구로 받지 않는다. health·zone 누락/이상, 명시적 센서 고장·estop은 기존 latch 규칙을 유지한다. 확정 emergency와 상대 요청 누락이 함께 타임아웃되면 일시 누락 예산을 적용하지 않는다. 정상 콜백 도착 순서 차이를 누락으로 확정하지 않는다.
- 한계 초과 latch는 정상 데이터가 다시 와도 자동 해제하지 않는다. 기존 정지 유지/MRC/수동 reset 절차를 따른다. 일시 정지 중 reset으로 예산을 지울 수 없다.

`/system/mode.reason`에 INPUT_MISSING_GRACE/RESPONSE_RECOVERED를 남기고 `/system/supervisor_response_grace`(std_msgs/String JSON)에 tick·stamp·누락 수·sim 경과·latched를 발행한다. 일시 정지는 기존 NORMAL/SCHOOL_ZONE 모드를 유지하지만 target은 항상 0/emergency=true다. 메시지 스키마를 추가하지 않는다. 이 진단 토픽은 별도 수집해야 하며 기존 CSV에 자동 포함된다고 가정하지 않는다.

기존 wire에는 AEB 거부 원인의 유형이 없어서, 이 정책은 선택한 AEB 응답 부재에도 적용된다. AEB의 기울기/yaw/객체 유효성 검사는 계속 요청 발행을 거부한다. 곡선 모델이나 연속 N틱 yaw 판정 자체를 고친 것은 아니다. 관측이 있는 아이의 양보 해제(B)와 곡선 모델(C)은 11/13 이후 범위다.

## 현재 노트북의 다음 검사

검증 배포 커밋의 `install_integration_p0_trials.sh`를 `/tmp`로 꺼내 실행한다. 설치기는 원본 부모 소스와 검토된 주석 차이만 허용하고 기존 trial을 백업한다. D44 private Fusion을 교체하지 않는다. 기존 CPU ROS 환경을 사용하며 GPU/CARLA 설치가 필요하지 않다.

```bash
bash scripts/run_supervisor_response_grace_checks.sh
```

16개 순수 로직과 ROS 20개(직접 입력 19개 + 실제 AEB/Health/Zone/Supervisor 연결 1개)를 검사한다. 통과 표시는 `SUPERVISOR_RESPONSE_GRACE_CHECK_PASS`이며 `~/pp_notes/supervisor_response_grace/`에 HTML·summary·로그를 저장한다. domain 89에 다른 시험 노드가 있으면 먼저 종료한다. 이는 실제 Fusion/C3/CARLA나 제동 거리 시험이 아니다.

## 이미 빌드된 통합 작업본에 전달

같은 배포 커밋의 `install_presentation_trials.sh`를 적용한다. control 6229322는 f049 이후 시나리오만 바뀌었고 제공자/launch 해시는 같아 기존 검증 기준에 해당한다. 새 전체 launch 선택은 다음과 같다. 이전 성공한 scenario·conf·controller·realtime·half·lockstep 인자는 그대로 추가한다.

```bash
P0_PYTHON=/usr/bin/python3 bash scripts/run_supervisor_response_grace_checks.sh
bash scripts/run_presentation_trial.sh mode:=carla method:=proposed p0_trial:=true response_grace:=true
# 기준 A도 같은 조건에서 method:=aeb로 별도 실행
```

가급적 **11/11 오전**, S2 4.5m/14m와 S3 conf 0.7/0.1배속을 변경 전후 동일 조건으로 비교한다. 첫 보류 틱 target=0/emergency=true, 다음 정상 틱의 복구, 긴 누락의 latch, 실제 PEDESTRIAN_YIELD/AEB_TTC 정지 원인을 CSV·상태 진단·영상으로 대조한다. 짧은 누락 복구만으로 횡단 후 양보 해제나 AEB 충돌 회피 성공을 판정하지 않는다.

노트북 CUDA/C3/ROS/클라이언트 준비는 통과했다. CARLA 서버 준비기는 [후순위 저장본](carla_server_smoke_notes.md)으로 보관하며 이번 검사의 선행 조건이 아니다. 팀원 답변은 [미발송 초안](drafts/2026-11-09-presentation-reply.md)에 저장한다.
