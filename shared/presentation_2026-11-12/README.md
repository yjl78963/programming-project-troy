# 11/12 발표 전 공유 자료 — 11/10 저녁 갱신

**후속 자료:** 댓글 6767739105의 실제 LiDAR·AEB 결과 대응은 [새 수정 시험 폴더](../integration_recovery_2026-11-10/README.md)에 있다. 이 폴더의 ZIP은 이전 37bd81f 자료로 보존하며, 새 시험에는 후속 폴더의 고정 소스를 사용한다.

**오늘 바로 할 순서:** [댓글 4개 요청별 상태와 팀원/이용재 실행 명령](TODAY_ACTIONS.md). 실행 코드는 같은 37bd81f이며 이 문서 추가만으로 재설치할 필요는 없다.

최신 팀 요청을 반영했다. **1m/s 크리프를 지도 후보로 먼저 시험한 뒤, LiDAR 후보로 바꾼다.** control은 bf12c9e, 새 시험 코드는 37bd81f다. 이전 응답 누락 정책 4bd1995의 실제 결과는 팀원이 11개 보고했으며 [결과표](REPORTED_RESULTS_20261110_CAP.csv)에 옮겼다. 원본 CSV/영상은 아직 직접 감사하지 않았다.

## 다운로드와 새 설치

[전달 ZIP](response_grace_handoff_20261110.zip) · [SHA-256](response_grace_handoff_20261110.zip.sha256). 비공개 저장소이므로 로그인 후 Download raw file로 받는다. 기존 4bd1995/1c76b10 ZIP과 달리 **이번 ZIP은 크리프/LiDAR 새 모듈이 있어 추가 설치가 필요**하다. 팀원의 기존 통합 작업본을 사용하며 보호된 integ.launch/context/risk_ctx/fusion_ctx는 교체하지 않는다.

```bash
sha256sum -c response_grace_handoff_20261110.zip.sha256
handoff_dir=$(mktemp -d "$HOME/pp_handoff_20261110.XXXXXX")
unzip -q response_grace_handoff_20261110.zip -d "$handoff_dir"
cd "$handoff_dir/response_grace_handoff_20261110"
INTEGRATION_WORKSPACE="$HOME/pp_integ" bash INSTALL_AND_CHECK.sh
```

이전 ZIP을 같은 이름으로 풀었다면 **새 빈 폴더에 풀어** 이전 설치 스크립트가 남지 않게 한다. 이미 새 ZIP을 풀었다면 마지막 명령만 실행한다. 통합 경로가 다르면 INTEGRATION_WORKSPACE를 바꾼다. 완료 표시는 `PRESENTATION_FILES_READY` 후 **`OCCLUSION_TRIAL_CHECK_PASS`**다. 새 검사 50개(순수 34·ROS 16)와 HTML/summary/로그를 남긴다. 기본 Python은 /usr/bin/python3, 필요하면 기존 검증 환경을 PRESENTATION_PYTHON/P0_PYTHON으로 지정한다.

## 1. 크리프 먼저: 지도 후보 유지

기존 전체 실행 명령의 controller:=own, conf 0.7, seed 1, 0.1배속 락스텝, half/model 등 나머지 인자는 유지한다. 아래는 전체 명령을 대체하는 값이 아니라 **변경할 선택값**이다.

```text
진입점: bash scripts/run_presentation_trial.sh
mode:=carla method:=proposed p0_trial:=true response_grace:=true
occlusion_creep:=true occluder_source:=map
```

도로 폭은 기존 성공 조건대로 Town10=3.5m, R1/R2=4.0m이며 left_lanes/right_lanes도 유지한다.

S3 → S2 4.5m → S2 14m 순서로 실제 크리프 진행·완주와 보행자 정지 우선을 확인한다. 크리프는 옆 가림에만 1.0m/s 바닥 상한을 주며 정지 가능 판정도 같은 기준이다. blocked corridor, PEDESTRIAN_YIELD/TRACK_NOT_REOBSERVED, 규칙 정지와 TTC는 계속 우선한다. 제어기의 실제 1.0m/s 추종은 현장 확인 대상이다.

## 2. 센서 후보 다음: 지도와 같은 조건 비교

위 지도+크리프 결과를 보존한 뒤 **occluder_source:=lidar만 변경**한다. 새 Zone 모듈은 PointCloud2/TF로 가림 차량 후보를 만들며 장애물 지도·GT를 구독하지 않는다. 경로·스쿨존 구간과 도로 폭은 기존 지도로 받고 평지 가정은 유지한다. 차량 의미 분류나 가림 뒤 가시성 해제까지 구현했다고 설명하지 않는다.

S3/S2/R1/R2에서 `/planning/occluder_status`와 지도 후보의 s_start/s_end/lateral_gap 실제 차이가 1m 이내인지, 정지·중심 거리 결과가 비슷한지 확인한다. 현재 합성 기하 비교는 통과했지만 실제 1m 오차는 미확인이다. 기본값은 creep=false/source=map이므로 기존 비교는 보존된다.

## 3. 기록과 AEB 원인 확인

실행 전 전달 폴더의 별도 터미널에서 기록을 시작한다. 실제 실행과 같은 ROS_DOMAIN_ID(기본 42/localhost)를 사용한다.

```bash
INTEGRATION_WORKSPACE="$HOME/pp_integ" RECORD_OCCLUDER_RAW=1 bash RECORD_DIAGNOSTICS.sh S3_lidar_creep
```

기존 전체 녹화에 LiDAR가 있으면 RECORD_OCCLUDER_RAW를 생략해 중복 대용량 기록을 줄일 수 있다. 시험 후 Ctrl+C로 bag을 마감한다. 새 occluder 상태, 제어·이벤트, 지도 경로/후보·TF도 함께 기록한다. 지도 후보는 관측/비교에만 쓰며 새 센서 노드의 입력은 아니다.

AEB 14m의 제동 중 기울기 초과는 원본이 없어 아직 확정하지 않았다. 해당 실행 bag에서 다음 읽기 전용 도구를 실행한다. 한계를 완화하거나 차량을 구동하지 않는다.

```bash
bash scripts/run_aeb_attitude_audit.sh --bag /원본/해당_실행_bag폴더
```

Ego/AEB 모델 거부 tick을 짝지어 tilt/yaw/둘 다/불일치/미기록을 분류한다. `AEB_ATTITUDE_AUDIT_COMPLETE`는 기록 분석 완료이며 주행 성능 PASS가 아니다. 실제 max_tilt/max_yaw_rate가 다르면 도구의 --max-tilt/--max-yaw-rate를 실제 값으로 맞춘다.

## 준비된 자료

- [최신 11개 보고 결과](REPORTED_RESULTS_20261110_CAP.csv) · [원문/한계](TEAM_REPORTED_RESULTS.json)
- [새 실험 입력표](RESULTS.csv) · [결과 검토](RESULT_REVIEW.md) · [버전 고정](VERSION_FREEZE.json)
- [오늘 순서와 담당](REMAINING_WORK.md) · [발표 초안](PRESENTATION_NOTES.md)
- [상세 구현/제약](OCCLUSION_TRIALS.md) · [클라우드 검증](NEW_TRIAL_VERIFICATION.json)
- [팀원 전달 초안](UNSENT_TEAM_NOTE.md) — 저장용, 자동 발송하지 않음
