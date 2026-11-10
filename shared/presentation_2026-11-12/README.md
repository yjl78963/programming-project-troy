# 11월 12일 발표 전 공유 자료와 실행 방법

**먼저 할 일: 팀원의 기존 CARLA 통합 환경에서 S3 / proposed를 새 Supervisor 정책으로 재시험한다.** 사용자 노트북의 ROS 20개 검사는 통과했다. 새 실제 S2/S3 결과는 아직 미수신이다.

## 다운로드

- [팀원 전달 ZIP](response_grace_handoff_20261110.zip) · [SHA-256](response_grace_handoff_20261110.zip.sha256)
- [남은 작업과 담당·기한](REMAINING_WORK.md)
- [실험 결과 입력표](RESULTS.csv) · [검토 기준](RESULT_REVIEW.md)
- [버전 고정 양식](VERSION_FREEZE.json) · [발표 초안](PRESENTATION_NOTES.md)

비공개 GitHub 저장소이므로 로그인 후 ZIP 파일 화면의 **Download raw file**로 저장한다. ZIP의 실행 코드는 검증한 `4bd1995bab3876cacdfa900346823d64dbd128b1`에 고정한다. 공유 문서의 새 커밋 때문에 검증 코드를 다시 설치하거나 검사를 반복할 필요는 없다.

## 1. 팀원이 설치·검사

ZIP과 SHA-256 파일을 같은 폴더에 받은 후 실행한다. 통합 경로가 다르면 `INTEGRATION_WORKSPACE`를 실제 기존 경로로 바꾼다.

```bash
sha256sum -c response_grace_handoff_20261110.zip.sha256
unzip -n response_grace_handoff_20261110.zip
cd response_grace_handoff_20261110
INTEGRATION_WORKSPACE="$HOME/pp_integ" bash INSTALL_AND_CHECK.sh
```

이미 압축을 풀었다면 마지막 명령만 실행한다. 완료 표시는 `PRESENTATION_FILES_READY` 후 `SUPERVISOR_RESPONSE_GRACE_CHECK_PASS`다. 설치기는 원본 부모/제공자/launch 해시를 검사하고 기존 trial은 백업한다. 기존 D44 확장 소스를 강제로 교체하거나 checkout/reset/merge하지 않는다. 기준이 달라 중단하면 오류를 그대로 확인한다.

기본 설치 Python은 /usr/bin/python3이며 기존 검증 환경을 쓸 경우 PRESENTATION_PYTHON/P0_PYTHON을 지정한다. 사전검사는 domain 89/localhost에서 수행한다. 같은 domain의 다른 시험을 종료한 뒤 실행하고, CARLA 실제 실행은 아래처럼 별도로 진행한다.

## 2. 새 진단을 별도 터미널에서 기록

압축을 푼 전달 폴더의 다른 터미널에서 먼저 실행한다. 기본 domain 42/localhost이며 실제 실행 터미널과 동일하게 맞춘다.

```bash
INTEGRATION_WORKSPACE="$HOME/pp_integ" bash RECORD_DIAGNOSTICS.sh S3_proposed_grace_on
```

그 다음 팀원이 기존에 사용한 **전체 실행 명령**의 scenario/method를 S3/proposed로 지정하고 `response_grace:=true`를 한 번 추가한다. 기존 controller·half·model·seed·락스텝 인자는 유지한다. 아래는 핵심 선택값이며 기존 전체 명령을 생략한 대체 명령이 아니다.

```text
진입점: bash scripts/run_presentation_trial.sh
mode:=carla method:=proposed p0_trial:=true response_grace:=true
conf:=0.7 realtime:=true realtime_rate:=0.1
scenario:=$PWD/scenarios/s3_occlusion_only.yaml
```

동작 중 `ros2 param get /supervisor response_grace_ticks`가 10, `response_grace_seconds`가 0.5인지 확인한다. 시험 종료 후 기록 터미널의 Ctrl+C로 bag을 마감한다. TRACE_DIR를 기존 CSV·로그·영상과 함께 보존한다. 관측 스크립트는 제어 명령을 발행하지 않는다.

## 3. S3 확인 후 S2와 기준 A

| 순서 | 시나리오 | 방식 |
|---|---|---|
| 1 | s3_occlusion_only.yaml | proposed |
| 2 | s2_parked_crossing_d4.5m.yaml | proposed |
| 3 | s2_parked_crossing_d14m.yaml | proposed |
| 4–6 | 위 세 시나리오 | aeb |

conf 0.7/0.1배속 등 같은 조건의 기존 정책(`response_grace:=false`)과 비교한다. 기존 d08ad58 결과를 쓸 때는 scenario·seed·controller·half 등 전체 조건이 같은지 확인한다. 다르면 기존 정책을 별도 실행한다. 새 상태는 기존 CSV에 자동 포함되지 않으므로 별도 bag의 `/system/supervisor_response_grace`를 사용한다.

첫 S3 결과부터 [검토 기준](RESULT_REVIEW.md)에 따라 확인하고 [RESULTS.csv](RESULTS.csv)에 기록한다. 실제 차량 재출발이나 보행자 정지 성공은 기록으로 판정한다. 현재는 설치·연결 합성 검증 완료와 실제 재시험 대기를 구분한다.

## 저장한 준비물

- 검증·설치·관측: [INSTALL_AND_CHECK.sh](INSTALL_AND_CHECK.sh), [RECORD_DIAGNOSTICS.sh](RECORD_DIAGNOSTICS.sh)
- 사용자 노트북 확인 근거: [verified_user_report.json](verified_user_report.json)
- 팀원에게 보낼 설명: [UNSENT_TEAM_NOTE.md](UNSENT_TEAM_NOTE.md) — 저장용 초안
- 발표 전 새 기능 요구는 최신 팀 요청 A에 집중한다. 관측 중 양보 해제(B), 곡선 AEB(C)는 11/13 이후다.
