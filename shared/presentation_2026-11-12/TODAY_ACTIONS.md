# 해당 PR 요청을 오늘 처리하는 순서

**22:05 한국 시간 후속:** [새 코멘트 대응 시험](../integration_recovery_2026-11-10/README.md)을 먼저 확인한다. 아래는 이전 6764116643 요청과 37bd81f 기준의 작업 기록이다.

대상: [댓글 6764116643](https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6764116643). 원문을 다시 확인했고 이전 구현 때와 본문/갱신 시각이 같다. 실행 소스는 **37bd81f**, control 기준은 **bf12c9e**를 유지한다. 새 코드 변경 없이 실행 준비와 담당을 명확히 했다.

[원문 재확인·실행 코드 대조 기록](REQUEST_STATUS.json).

## 요청 4개와 현재 상태

| 댓글 항목 | 우리 쪽 준비 | 오늘 남은 확인 |
|---|---|---|
| 1. 크리프 먼저 | 기본0/opt-in 1m/s 구현, stop-cap/envelope 일치와 보행자 우선 순수/ROS 검증 완료 | 팀원 기존 CARLA에서 지도+크리프 S3 진행·완주, S2 보행자 정지 확인 |
| 2. LiDAR 가림 후보 | 센서/TF 기반 5틱 정지 클러스터와 launch 선택 구현, 입력 누락/기하/연결 검증 완료 | 1번 뒤 같은 조건 S2/S3/R1/R2 지도 대비 후보 오차≤1m와 결과 확인 |
| 3. 버전·발표 메모 | bf12c9e와 기존4bd1995 실제11개 팀원 보고, 중심 거리 정의, S1 29.42/초과0틱 반영 완료 | 새 실행의 실제 설정·영상이 오면 VERSION_FREEZE/RESULTS/발표 표 확정 |
| 4. AEB 누락 원인 | 읽기 전용 bag 분석기와6종 분류·입력 불변 검증 완료 | 실제 Ego/AEB 상태 원본을 분석해야 tilt 초과 확정 가능 |

새 검사50개·기존 회귀48개 통과 기록과 실행 소스14개 해시를 다시 대조했다. 구현이 동일하므로 이 문서 때문에 같은 검사를 다시 돌리지는 않았다. 실제 새 CARLA 목표는 아직 미확인이다.

## A. 팀원이 기존 통합 환경에서 먼저 실행

ZIP 다운로드를 거치지 않고도 아래 블록으로 동일한 검증 커밋을 추가 설치할 수 있다. 기본 경로는 보고된 `~/pp_integ`이며 다른 실제 경로를 쓰면 INTEGRATION_WORKSPACE를 지정한다. 이미 37bd81f를 설치하고 OCCLUSION_TRIAL_CHECK_PASS를 받았다면 재설치/반복 검사 대신 그 결과를 보존한다.

```bash
bash <<'TODAY_OCCLUSION_CHECK'
set -e
cd "${INTEGRATION_WORKSPACE:-$HOME/pp_integ}"
trial_rev=37bd81f0e9dc990cfe8dee14b7d059cad0ca3760
git fetch origin "$trial_rev"
trial_installer=$(mktemp /tmp/pp_occlusion_today.XXXXXX.sh)
git show "${trial_rev}:scripts/install_presentation_trials.sh" > "$trial_installer"
bash "$trial_installer" "$trial_rev"
P0_PYTHON="${P0_PYTHON:-/usr/bin/python3}" bash scripts/run_occlusion_trials_checks.sh
TODAY_OCCLUSION_CHECK
```

완료 표시는 **OCCLUSION_TRIAL_CHECK_PASS**다. 이후 [README](README.md)의 기존 전체 명령 보존 원칙대로 지도+크리프 S3→S2를 먼저 실행한다. `response_grace:=true occlusion_creep:=true occluder_source:=map`을 선택하고, 그 결과를 보존한 뒤 source만 lidar로 바꾼다. raw bag/진단·CSV·전체 명령을 같이 기록한다.

## B. 이용재가 병행할 AEB 원본 분석

실제 원본 아카이브/_look 파일은 현재 작업공간에 없다. 최소 `/ego/state`와 `/planning/aeb_status`가 들어 있는 마감된 해당 AEB 14m bag이 필요하다. target/mode도 있으면 같은 tick의 정지 원인을 함께 표시한다. `ros2 bag info`로 토픽이 있는지 확인한다.

원본을 받은 뒤 현재 노트북에서 분석한다면 아래 블록은 기존 P0 부모/주석 변형을 검사하고 분석 도구를 추가 설치한다. D44 private Fusion을 교체하지 않는다. 팀원 통합 환경에 A 단계 설치가 끝났다면 이 준비 블록은 필요 없다.

```bash
bash <<'PREPARE_LOCAL_AEB_AUDIT'
set -e
cd ~/programming-project-troy
trial_rev=37bd81f0e9dc990cfe8dee14b7d059cad0ca3760
git fetch origin "$trial_rev"
trial_installer=$(mktemp /tmp/pp_aeb_audit_today.XXXXXX.sh)
git show "${trial_rev}:scripts/install_integration_p0_trials.sh" > "$trial_installer"
bash "$trial_installer" "$trial_rev"
PREPARE_LOCAL_AEB_AUDIT
```

다음의 `/실제/원본/bag경로`를 받은 bag 경로로 바꿔 실행한다. 팀원은 기존 통합 작업본에서 같은 audit 명령을 쓸 수 있다.

```bash
cd ~/programming-project-troy
P0_PYTHON="$HOME/pp_venvs/detector_cpu/bin/python" bash scripts/run_aeb_attitude_audit.sh --bag /실제/원본/bag경로
```

summary의 rejected_ticks/classifications/rows를 확인한다. 기록된 모델 거부 tick과 Ego의 roll/pitch/yaw를 짝지어야 원인 근거가 된다. `AEB_ATTITUDE_AUDIT_COMPLETE`는 분석 완료이고 제동 성능 PASS가 아니다. 필요한 토픽이 없거나 한계 내/미기록이면 tilt 원인을 확정하지 않는다. 원본 없이 추정으로 max_tilt를 바꾸지 않는다.

## C. 오늘 완료로 묶을 자료

새 설치 검사 HTML/summary/로그, 첫 S3의 CSV·진단 bag·영상·전체 명령을 먼저 받는다. 이용재는 [RESULT_REVIEW](RESULT_REVIEW.md)에 따라 검토하고 [RESULTS](RESULTS.csv)와 [VERSION_FREEZE](VERSION_FREEZE.json)의 실제 값을 채운다. AEB audit 결과는 동시에 검토한다. 그 다음 센서 비교와 [발표 초안](PRESENTATION_NOTES.md)을 갱신한다.

스쿨존 표지 검출 학습·새 시연 영상 제작은 해당 댓글에서 팀원이 맡은 일이다. D/E2/G/B/C는 발표 뒤 요청이며 오늘 새 선행 작업으로 추가하지 않는다.
