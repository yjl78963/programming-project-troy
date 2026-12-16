# 발표 전 수정 인계 — 2026-11-09 KST

**최신 우선순위:** [11/09 22:56 KST 실험 보고와 Supervisor 일시 누락 카드](supervisor_response_grace_notes.md)를 먼저 따른다. AEB 출발은 팀원 확인, 새 발표 전 요청은 응답 누락 영구 latch 완화(A)다. 아래 3개 수정 설명은 이전 전달 범위이며 B/C 추가 요청은 11/13 이후다. 실제 S2 제안 방식 정지는 INPUT_MISSING latch로 보고돼 알고리즘 정지 성공과 구분한다.

사용자가 전달한 최신 연구실 보고: C3와 전체 노드의 폐루프가 P0 Supervisor/Risk로 동작하고 S2·S5·S6에서 아이 앞 정지했다. 다음 필요 항목은 11/10 오전 AEB 미세 음수 속도, 가능하면 11/11 오전 마지막 관측 기반 양보 해제와 50m 밖 오검출 제외다. 이것은 사용자 전달 보고이며 해당 CSV/녹화본을 클라우드에서 독립 검증한 결과는 아니다. 노트북 CPU 검출 준비는 발표 전 선행 조건에서 제외한다.

추가 반영(11/09): [실제 출발 yaw 거부 보고에 대한 수정](aeb_yaw_trial_notes.md). 직선 평가 프로필 max_yaw_rate=0.05를 새 위임 launch에서 적용하고 max_tilt=0.02를 유지한다. AEB 사전검사에 yaw 회귀 9개를 추가했다.

## 제공한 최소 수정

| 항목 | 구현 | 확인할 범위 |
|---|---|---|
| AEB | −0.05 ≤ v < 0 및 부호가 음수인 0을 내부 Ego 사본에서 +0으로 보정. 원본/header/tick 보존, 원값 진단, 실제 역주행·NaN/Inf 거부 유지 | 기존 AEB 코어 25·ROS 18과 새 P0 연결 13개, 실제 네 프로세스 launch |
| 양보 해제 | ID별 마지막 신뢰 관측이 최초 진입 쪽의 반대편 경로 폭 밖이고 다시 경로로 향하지 않거나, 자차 뒤쪽 기준을 통과하고 더 빠르게 재진입하지 않는 조건이 시뮬레이션 1초 유지 | 순수 로직 14개와 현재 팀 제공자를 사용한 실제 ROS 연결 |
| 50m 제외 | POSITION_RANGE_INVALID 중 **최소 거리·유한 좌표·발/지면·LiDAR 깊이 일치 검사가 통과한 범위 초과**만 제외하고 나머지 객체를 추적·발행. 제외 인덱스/거리/수를 fusion_status에 기록 | 순수 로직 8개와 실제 Fusion ROS 발행/거부 사례 |

양보 해제는 예측 위치나 만료로 해제하지 않는다. 마지막 관측 원점 측면이 없으면 반대편 판정은 보류한다. 경로 폭은 `max(자차 반폭+0.5m, 기존 보행자 충돌 폭)`이다. 뒤쪽 판정에는 기존 rear_offset·pass_margin과 보행자 반경을 유지한다. 입력/health 누락·틱 누락·시각 역행/정지·0.25초 초과 sim 간격이면 누적이 초기화되고, 경로 변경/세션 변경은 이전 양보 해제 근거를 지운다. ID 하나의 해제가 다른 ID를 풀지 않으며 재관측된 경로 안 보행자는 다시 양보한다. 기존 가림 구간 속도 제한은 계속 적용한다. risk_status에 released_track_ids와 LAST_OBSERVATION_NO_PREDICTION_1S를 남긴다.

50m 밖처럼 보이는 박스라도 LiDAR 깊이 불일치·발 미확정·지원점 부족 등 다른 오류이면 계속 보류한다. `POSITION_RANGE_INVALID`라는 문자열만 보고 전부 버리지 않는다. 따라서 연구실의 특정 배경 박스가 이 제외 조건을 만족하는지는 실제 CSV/로그로 확인해야 한다. 첫 관측 속도 미확정 처리는 기존 규칙을 유지한다.

velocity_unknown의 새 메시지/전달 규약, 일반 객체 단위 실패 허용, a_brake=3.0, 처리량/QoS 변경은 이번 최소 수정에 적용하지 않았다. 기본 YAML·메시지·기존 노드·팀 launch 파일은 수정하지 않는다. 기존 팀의 지면/발/도로 제공자를 사용하며 이 검사로 그 가정의 실제 정확도를 확정하지 않는다.

## 연구실 통합 저장소 설치·검사

최우선 실행은 [AEB 우선 사전검사와 현장 시험 카드](research_priority_runbook.md)다. 새 `run_research_priority_checks.sh`는 AEB 13개를 먼저 실행한 뒤 아래 양보/Fusion 검사를 이어 확인하고 하나의 HTML/summary로 묶는다. 최상위 통과 표시는 RESEARCH_PRIORITY_CHECK_PASS다.

장비를 따로 준비할 필요는 없다. 현재 노트북에서 pp_integration 누락/기존 Fusion 차이가 있으면 [별도 폴더 준비기](isolated_integration_notes.md)를 먼저 사용한다. 아래 추가 설치기는 **control f0494ebe와 PR #3이 이미 구성·빌드된 통합 작업본**에 적용하는 경로다. 별도 합성 검사 폴더에 이 설치기를 다시 적용하거나 전체 CARLA 준비가 끝났다고 간주하지 않는다.

검증한 40자리 배포 커밋을 fetch한 뒤 그 커밋의 `scripts/install_presentation_trials.sh`를 `/tmp`로 꺼내 `bash /tmp/install_presentation_trials.sh <배포커밋>`으로 실행한다. 설치기는 원본 부모 코드와 control 제공자/launch 해시를 먼저 검사한다. 다르면 덮어쓰거나 checkout/merge하지 않고 중단한다. 같은 이름의 기존 trial 파일이 다르면 백업하며 추가 Python 파일과 별도 launch만 배치한다. 기본 python은 ROS Humble의 /usr/bin/python3, 필요 시 PRESENTATION_PYTHON을 지정한다.

기존 통합/브리지/시험 노드를 종료한 다음 검사한다. domain 89/localhost이며 합성 데이터만 사용한다.

```bash
bash scripts/run_presentation_checks.sh
```

예상: 순수 로직 14+8개 OK, 실제 ROS 연결 4개, `PRESENTATION_FIXES_CHECK_PASS`. `~/pp_notes/presentation_fixes/`에 HTML/summary/로그를 저장한다. C3 추론·CARLA·차량 동작은 이 검사에서 실행하지 않는다.

## 기존 전체 파이프라인에 적용

팀 기존 명령에서 실행 진입점만 `bash scripts/run_presentation_trial.sh`로 바꾸고 기존 scenario/controller/realtime/half 등 인자를 그대로 전달한다. **p0_trial:=true가 필요하다.** 예를 들어 기존 S2 기본 설정을 사용한 기준 A 선택은 다음과 같다. 실제 연구실 인자는 이전에 성공한 설정을 유지한다.

```bash
bash scripts/run_presentation_trial.sh mode:=carla method:=aeb p0_trial:=true
```

제안 방식은 method:=proposed를 사용한다. 별도 AEB/Health/Zone/Supervisor를 함께 시작하지 않는다. 이 별도 launch는 기존 integ.launch를 원문 해시로 확인해 위임하며 선택만 바꾼다.

- AEB → pp_safety.aeb_speed_trial.
- Risk → pp_planning.presentation_risk (현재 pp_integration 제공자 + P0 보정 + 1초 해제).
- Fusion → pp_tracking.presentation_fusion (현재 지면/발 제공자 + 제한된 범위 초과 제외).
- Supervisor → 기본은 기존 P0 시작 모듈, `response_grace:=true`일 때 새 bounded 응답 누락 시험 모듈. detector/bridge/controller/시나리오·QoS는 기존 팀 launch 선택을 따른다.

conf 기본값도 기존 launch/YAML을 따른다. 0.6 복귀는 새 제외 진단과 원래 BG 박스 사례를 먼저 확인하면서 시험한다. 설치나 합성 PASS만으로 conf 0.6의 해당 실험이 해결됐다고 기록하지 않는다.

우선 11/10 오전 기준 A의 정지 시작·정규화 진단·출발·아이 앞 정지를 확인하고, 가능하면 11/11 오전 S7/재출발 및 S1을 확인한다. S1 횡단보도 규칙 제공 여부는 별도이며 이번 S2 제공자 시험이 그 법규 문맥을 추가하지 않는다. 동일 시나리오/seed/config의 변경 전후 CSV와 녹화본을 보존해 정지/해제 tick, released_track_ids, range_excluded 이유, target 속도/emergency/latch를 대조한다. 클라우드에서는 실제 연구실 CARLA 실행이나 제동 성능을 검증하지 않았다.

팀원에게 보낼 답변 초안은 저장했고 자동 게시하지 않는다.
