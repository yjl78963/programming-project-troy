# 2026-11-08 오늘 실행 순서

> 11/09 후속: D49 노트북 전체 검출 캐시까지 확인했다. D50도 노트북 완료다. 다음은 10번 AEB·발표 전 최소 수정이며 [최신 우선순위](2026-11-09-priority.md)를 따른다.


현재 완료 기록은 D45 저장 결과 감사와 노트북 P0 합성 검사 25개다. 아래 P0는 기존 launch에 자동 적용하지 않는 시험 구현이며, 실제 ROS Humble·Python 3.10의 합성 입력으로 Supervisor 19개, Risk 6개를 검증했다. 계획·판단 코어 140개 회귀도 통과했다. 실제 C3 통합·CARLA 폐루프는 별도로 남아 있다.

## 공통 준비

`~/programming-project-troy`에서 검증 커밋을 fetch한 뒤 `install_integration_p0_trials.sh <40자리 SHA>`를 실행한다. 이 설치기는 기준 소스의 SHA를 먼저 확인하고 새 시험 파일·문서·독립 감사 도구만 설치한다. 원본 Supervisor/Risk/메시지/YAML을 바꾸지 않는다. 기존 같은 이름 파일이 다르면 `~/pp_notes/integration_p0/install_backup_*/`에 보존한다. 다른 브랜치/메시지 변경으로 SHA가 다르면 설치를 중단하고 해당 경로를 보고한다.

노트북에서 11/08 제공한 두 파일은 미추적 상태이고 검증본에서 주석 3곳만 빠져 있었다. 두 파일의 실제 내용과 Python 3.10 AST를 비교한 [호환성 기록](../results/integration_p0_source_compatibility_2026-11-08.json)을 근거로 해당 **정확한 두 해시만** 추가 허용한다. 원본 파일을 복원·교체할 필요가 없다. 다른 내용 변경은 계속 중단한다. 설치 기록에 실제 원본 SHA를 남긴다. `git diff <커밋>`의 deleted 표시는 미추적 파일에서도 나올 수 있으므로 그 출력만으로 파일 누락을 판단하지 않는다.

ROS Humble과 기존 `install/setup.bash`, `~/pp_venvs/detector_cpu/bin/python`이 필요하다. ROS 검사용 실행기는 ROS_DOMAIN_ID=89, ROS_LOCALHOST_ONLY=1을 사용한다. D47~D50의 파일 점검·오프라인 추론/결합은 ROS 노드나 bag play를 시작하지 않는다. 이 도메인의 다른 테스트/노드는 종료한 상태에서 **한 번에 하나씩** 실행한다. 다른 Python은 `P0_PYTHON`으로 명시한다.

## 1. Supervisor 시작 시 MRM 고정 — 11/10 오전까지

**노트북 합성 검사 확인 완료:** 사용자 업로드 summary에서 `part=supervisor`, 19/19 PASS와 기록된 6개 소스 SHA를 확인했다. [사용자 결과 기록](../results/integration_p0_supervisor_user_report_2026-11-08.json). 기본 launch 적용·실제 CARLA 폐루프는 남아 있으며, 다음 실행은 2번 Risk다.

```bash
cd ~/programming-project-troy
bash scripts/run_integration_p0_trial.sh supervisor
```

검사하는 동작: 정지한 첫 Ego부터 목표 0/emergency=false로 대기한다. 방식별 필수 입력과 정상 health가 3개 연속 유효 tick이면 다음 새 tick부터 기존 운용으로 넘어간다. 첫 Ego부터 steady 실시간 5초가 지나면 STARTUP_TIMEOUT으로 latch한다. estop·명시적 고장·잘못된 입력·실제 emergency·움직이는 초기 Ego는 대기 상태로 가리지 않는다. 완료 뒤 기존 0.8초 응답 기한과 reset 조건을 유지한다.

통과: `INTEGRATION_P0_ROS_CHECK_PASS`, summary의 `part=supervisor`, `case_count=19`, `status=passed`. 실패하면 출력된 RESULT_DIR의 summary.json과 LOG_FILE을 보존하고 다음 통합 적용은 보류한다.

이 시험 후 실제 통합 연결에서는 `supervisor_startup_trial.StartupSupervisor`를 명시적으로 선택해야 한다. 단독 실행은 `python -m pp_planning.supervisor_startup_trial`이며 같은 도메인에 기존 Supervisor를 동시에 띄우면 안 된다. 기존 `ros2 run pp_planning supervisor`와 integ.launch는 자동으로 바뀌지 않는다.

## 2. Risk 미세 음수 속도 — 11/10 오전까지

**노트북 합성 검사 확인 완료:** `part=risk`, 6/6 PASS와 기록된 6개 소스 SHA를 확인했다. [사용자 결과 기록](../results/integration_p0_risk_user_report_2026-11-08.json). Supervisor와 같은 소스로 P0 총 25개가 통과했으며, 다음은 3번 제안 검토다.

1번 결과를 저장한 다음 실행한다.

```bash
cd ~/programming-project-troy
bash scripts/run_integration_p0_trial.sh risk
```

검사하는 동작: −0.05 ≤ v < 0m/s만 판단용 EgoState 사본에서 0으로 만든다. −0.05보다 작은 속도·NaN/Inf와 음수 route_s 거부는 유지한다. 원본 Ego/bag을 바꾸지 않으며 문맥 누락을 정상으로 바꾸지 않는다. `/planning/ego_speed_normalization` JSON 진단에 tick·raw_speed·used_speed·normalized를 남긴다. 중복 입력은 다시 세지 않는다.

통과: `INTEGRATION_P0_ROS_CHECK_PASS`, summary의 `part=risk`, `case_count=6`, `status=passed`.

실제 통합의 제공자 wrapper에서만 `risk_speed_trial.SpeedToleranceRisk`를 선택하도록 별도 연결해야 한다. 단독 모듈 실행은 제공자를 만들어 주지 않으므로 통합 검증을 대신하지 않는다. `integ.launch`의 현재 Risk 선택은 유지했다.

P0 후속 통합 순서: 선택 가능한 trial launch/제공자 wrapper → 실제 C3·정상 문맥의 저속 개루프 → 정지 시작·3틱 준비·다음 tick 출발과 estop/센서 손실/운용 중 입력 손실의 폐루프 확인. 현재 합성 검사 PASS만으로 폐루프 완료를 표시하지 않는다.

## 3. 양보 해제·객체 단위 Fusion 의견 — 11/09 밤까지

[검토표와 사례](../proposals/2026-11-08-yield-and-object-fusion.md), [미발송 답변 초안](../drafts/2026-11-08-integration-reply.md)을 차례로 검토한다. 양보 해제의 ID별 시각·경로·재가림 조건, 부분 실패를 소비자까지 전달하는 계약, velocity_unknown의 메시지/설치 호환, 거리와 발 위치의 차이를 판단 항목으로 정리했다.

P0 노트북 결과를 반영한 의견 초안을 완성했다. 소실 보행자 hold를 기본으로 유지할 조건, 예측 만료와 시각/ID별 해제, 부분 프레임을 소비자까지 전달하는 계약, 속도 미확정·거리/발 위치의 구분을 제안으로 정리했다. 초안은 미발송이다. 새 메시지 기본값·자동 양보 해제·불확실한 위치 승격을 적용하거나 팀원 제안을 자동 수락한 상태가 아니다. 구현 목표는 가능하면 11/11 오전이며 의견 기한과 구분한다.

## 4. D45 저장 결과 감사 — 위 작업 뒤

**노트북 실행 확인 완료:** 원래 D44 1,884행을 재분석해 D45 summary와 HTML을 정확히 대조했다. [사용자 결과](../results/day45_fusion_clock_qos_audit_user_report.json). BEST_EFFORT 882/882와 RELIABLE 880/882+거부 2개, 양쪽 NOT_READY를 유지한다. 재실행은 필요하지 않다.

```bash
cd ~/programming-project-troy
bash scripts/run_day45_saved_audit.sh
```

기본 입력은 사용자가 완료한 `~/pp_notes/day44/fusion_clock_qos_uzltc9n_`이다. 다른 D44 폴더는 첫 인자로 명시한다. 저장 원본과 D43 연결의 SHA를 먼저 검증하므로 파일을 옮겼거나 변경했다면 임의로 검사 해제/경로 치환하지 않는다. 기존 데이터만 분석하며 ROS 재생은 없다.

통과: `FUSION_CLOCK_QOS_AUDIT_COMPLETE`, 새 `index.html`, `summary.json`, `frames.csv`, `queue_context.json`이 모두 생성된다. 원래 D44의 BEST_EFFORT 882/882, RELIABLE 880/882 + COMPUTE_DEADLINE 2개와 양쪽 NOT_READY 판정을 보존해야 한다. 이 감사 완료는 20Hz READY를 뜻하지 않는다.

공유할 결과: 1·2번은 각 LOG_FILE과 RESULT_DIR/summary.json, D45는 index.html·summary.json과 마지막 완료 출력. 클라우드 검증 결과는 [별도 기록](../results/integration_p0_ros_2026-11-08.json)에 저장했다.

## 5. D46 P0 제공자 결합 합성 ROS 검사 — 노트북 완료

[범위와 7개 사례](../p0_context_trial_notes.md)를 확인한다. 새 검증 커밋의 설치기로 추가 파일을 설치한 뒤 실행한다.

```bash
cd ~/programming-project-troy
bash scripts/run_p0_context_trial.sh
```

완료: `INTEGRATION_P0_CONTEXT_CHECK_PASS`, status=passed, case_count=7. index.html·summary.json·마지막 출력을 공유한다. D46은 사용자 노트북에서도 7/7 PASS를 확인했다. [사용자 결과](../results/day46_p0_context_user_report.json). 실제 C3 추론·MCAP 재생·CARLA 폐루프 성공이나 기존 integ.launch의 선택 변경을 뜻하지 않는다.

## 6. D47 P0 launch 사전 점검 — 노트북 완료

[선택할 판단 launch와 점검 범위](../p0_launch_preflight_notes.md)를 확인한다. 새 설치기 실행 뒤 아래 명령으로 노트북 자원을 읽기 전용 점검한다.

```bash
cd ~/programming-project-troy
bash scripts/run_p0_launch_preflight.sh
```

완료 표시는 `P0_INTEGRATION_PREFLIGHT_COMPLETE`다. index.html·summary.json·마지막 출력을 확인한다. pending과 core_trial_ready는 통합 실행 PASS와 구분한다. bag 재생·C3 모델 로딩·추론·노드 시작·설정 변경은 이 명령에서 수행하지 않는다.

노트북 결과는 core_trial_ready=true다. [확인 기록](../results/day47_p0_launch_user_report.json). 모델 미배치·기존 검출 설정·pp_integration 미설치를 구분했다.

## 7. D48 C3 배치·CPU 샘플 추론 — 노트북 완료

검토한 C3 ZIP 또는 모델을 Ubuntu ~/Downloads에 둔 뒤 새 설치기로 추가 파일을 설치한다. [파일 조건·범위](../c3_cpu_sample_notes.md)를 따른다.

```bash
cd ~/programming-project-troy
bash scripts/run_c3_cpu_sample.sh
```

통과 표시는 `C3_CPU_SAMPLE_CHECK_PASS`, status=passed, sample_count=3이다. 새 index.html·summary.json·마지막 출력을 확인한다. 파일이 없으면 NEEDS_MODEL로 보고하며 기존 모델/설정을 바꿔 통과시키지 않는다. 실제 사용자 bag 추론은 다음 사용자 실행이며, 클라우드 검증은 검토한 실제 C3와 합성 MCAP 7장 중 3장으로 수행했다.

D48 사용자 실제 MCAP 샘플 3장이 통과했다. [확인 기록](../results/day48_c3_cpu_sample_user_report.json). C3는 ~/pp_models/carla_c3_v1.pt에 검토한 해시로 배치됐고 기존 설정은 보존됐다.

## 8. D49 C3 전체 검출 bag 생성 — 노트북 완료

새 설치기 실행 뒤 아래 명령을 사용한다. [범위·출력·통과 조건](../c3_detection_cache_notes.md)을 확인한다.

```bash
cd ~/programming-project-troy
bash scripts/run_c3_detection_cache.sh
```

통과: `C3_DETECTION_CACHE_PASS`, 원본/처리/검출 메시지/재읽기 모두 294, D48 샘플 3개 일치. 진행은 C3_CACHE_PROGRESS로 출력한다. index.html·summary.json·마지막 출력을 공유한다. 실제 bag 전체 추론은 이번 사용자 실행이며 클라우드에서는 합성 MCAP 7개 전체와 오류 거부 12개를 검증했다. 정확도·실시간 20Hz·ROS 판단/제어 성공 판정은 포함하지 않는다.

11/09 확인: 사용자 실제 결과는 294개 전체 처리·저장·재읽기, 29프레임/31박스, 빈 검출 265개, D48 샘플 3개 일치다. [확인 기록](../results/day49_c3_detection_cache_user_report.json). CPU predict p95는 225.12ms이며 전체 파이프라인 READY 판정은 아니다.

## 9. D50 C3 단일 재생 bag 준비 — 노트북 완료

[오늘 우선순위](2026-11-09-priority.md)와 [실행·출력 조건](../c3_replay_bag_notes.md)을 확인한다. 새 검증 커밋 설치 뒤 실행한다.

```bash
cd ~/programming-project-troy
bash scripts/run_c3_replay_bag.sh
```

D49 캐시와 원본 센서·지도·TF·clock을 하나의 MCAP으로 결합하고 모든 메시지의 바이트·기록 시각·개수·QoS를 다시 읽어 검사한다. GT 제외, 추론/ROS 재생은 수행하지 않는다. 통과는 `C3_REPLAY_BAG_PASS`, 예상은 294프레임/11토픽/2,062메시지다. index.html·summary.json·마지막 출력을 공유한다.


## 10. D51 AEB·연구실 발표 전 최소 수정 — 현재 우선

사용자 전달로 기존 연구실 C3/P0 전체 폐루프의 S2·S5·S6 정지가 확인됐으며 노트북 추가 검출 준비는 발표 전 선행 조건에서 제외한다. [연구실 최소 수정 3개](../presentation_fixes_handoff.md)와 [최신 우선순위](2026-11-09-priority.md)를 따른다. 연구실 통합 저장소용 설치기로 추가 모듈을 설치한 뒤 `bash scripts/run_presentation_checks.sh`로 순수 로직 14+8 및 실제 ROS 연결 4개를 확인한다. 통과는 PRESENTATION_FIXES_CHECK_PASS다. 실제 전체 실행은 별도 wrapper launch로 선택한다.

pp_integration이 없는 노트북의 [AEB·P0 연결 검사](../p0_aeb_trial_notes.md)는 `bash scripts/run_p0_aeb_trial.sh`이며 13개, P0_AEB_INTEGRATION_CHECK_PASS가 기준이다. 연구실용 installer는 현재 control 제공자·launch의 SHA를 요구하므로 두 설치 대상과 완료 표시를 구분한다.

최우선 공통 진입점은 [AEB 우선 사전검사와 현장 시험 카드](../research_priority_runbook.md)다. 연구실 설치 후 run_research_priority_checks.sh에서 AEB 13개를 먼저 확인하고 로직 22개·ROS 4개로 진행한다. 이 결과의 최상위 표시는 RESEARCH_PRIORITY_CHECK_PASS다.

D51 사용자 노트북 AEB·P0 결과는 13/13 PASS로 확인했다. [소스 16개·HTML·정규화 진단 검증](../results/day51_p0_aeb_user_report.json). 다음은 연구실 통합 PC에서의 사전검사와 실제 기준 A 회귀이며, 노트북에서 연구실 원본을 강제 복원해 진행하지 않는다.
