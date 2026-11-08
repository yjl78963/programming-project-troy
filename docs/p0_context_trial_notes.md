# D46 P0 제공자 결합 합성 ROS 검사

2026-11-08 KST. 사용자 노트북 D45 저장 결과 감사와 P0 개별 25개 검사 완료 뒤, 제공자를 포함해 두 P0 모듈이 함께 동작하는지 확인하는 단계다. 클라우드 ROS Humble/Python 3.10에서 7개가 통과했고, 이후 사용자 노트북에서도 7/7 PASS를 확인했다. [사용자 기록](results/day46_p0_context_user_report.json). 다음은 [D47 launch 사전 점검](p0_launch_preflight_notes.md)이다.

## 연결 범위

`ContextSpeedToleranceRisk(RiskEvaluatorCtx, SpeedToleranceRisk)`는 팀원 문맥 제공자 wrapper와 P0 속도 보정을 cooperative super로 연결한다. 기존 Risk 상태 진단과 superseded/wait 이유가 유지되는지 같이 확인한다. 같은 executor에 `StartupSupervisor`, 실제 HealthMonitor·ZoneInfoManager를 붙인다. 지도·Ego·카메라/LiDAR 수신·ObjectArray는 명시적인 합성 입력이다.

제공자 참조는 control `790f8fe2a72ee18719b1cba20160adbc482c23f9`의 `context.py`, `risk_ctx.py`를 `_integration_reference`에 원문 그대로 저장했다. 파일 SHA는 reference.json으로 검증한다. 새 trial 모듈을 선택할 때만 사용하며 기존 pp_integration·integ.launch·메시지·설정·부모 노드를 바꾸지 않는다. 이 복사본은 향후 control 변경을 자동 반영하지 않으므로 참조 커밋을 결과에 남긴다.

검사에서 사용하는 제공자는 S2 규칙 false·zone_config의 형상 값·경로 기준 차도 가장자리다. 차로 폭 3.5m, left_lanes=1은 합성 검사 조건이다. context.py 안 지면/발 함수는 이 검사에서 사용하지 않는다. 일괄 발 가시성이나 평지 전제를 실측 근거로 채택한 시험이 아니다. 현재 Object 메시지와 기존 소실 보행자 hold를 유지하며 velocity_unknown/자동 양보 해제 제안을 적용하지 않는다.

## 7개 검사

| 검사 | 확인 내용 |
|---|---|
| context_normalization_and_three_tick_startup_together | 실제 제공자 wrapper를 통한 미세 음수 보정 진단, 3틱 정지 대기, 다음 tick 정상 속도, Risk PUBLISHED 진단 |
| invalid_initial_speed_cannot_complete_readiness | −0.05m/s 미만 속도 거부, 시작 준비 횟수 증가 금지 |
| missing_objects_breaks_streak_and_fresh_context_recovers | 객체 입력 누락으로 3틱 연속이 끊기고, 새 정상 3틱 뒤 다음 tick부터 복구 |
| runtime_invalid_speed_withheld_and_supervisor_latches | 운용 중 유효하지 않은 속도는 Risk 요청 보류, 기존 Supervisor 응답 기한 뒤 latch |
| existing_missing_pedestrian_hold_not_auto_released | 정상 양보 뒤 보행자가 소실돼도 기존 hold 유지 |
| context_requests_cannot_clear_estop_latch | 제공자 정상 요청이 estop latch를 지우지 않음 |
| actual_health_fault_stays_latched_with_context | 실제 HealthMonitor의 카메라 6틱 누락 판정이 기존 센서 고장 경로와 latch로 이어짐 |

## 실행

새 검증 커밋의 `install_integration_p0_trials.sh`를 사용한다. 검토한 노트북 주석 차이 해시도 계속 허용하며 기존 부모 소스는 보존한다. 별도 빌드나 기존 launch 변경 없이 runner가 pp_planning 소스 경로를 선택한다.

```bash
cd ~/programming-project-troy
bash scripts/run_p0_context_trial.sh
```

ROS_DOMAIN_ID=89와 ROS_LOCALHOST_ONLY=1에서 단독 실행한다. Python 기본값은 `~/pp_venvs/detector_cpu/bin/python`, 다른 Python은 P0_PYTHON으로 지정한다. 기본 결과는 `~/pp_notes/day46/p0_context_*/`의 index.html·summary.json이며 LOG_FILE도 출력한다.

통과: `INTEGRATION_P0_CONTEXT_CHECK_PASS`, summary의 status=passed, case_count=7. JSON에는 실제 사용한 소스 SHA와 제공자 참조 커밋을 남긴다.

이 결과는 실제 C3 추론·원본 MCAP 재생·CARLA 폐루프 또는 20Hz READY를 뜻하지 않는다. 다음 실제 통합에서는 같은 두 trial 모듈을 선택하는 opt-in launch 연결과 실측 입력 검증이 별도로 필요하다. D44/D45의 NOT_READY 판정은 그대로 유지한다.
