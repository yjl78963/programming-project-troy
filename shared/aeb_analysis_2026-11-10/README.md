# AEB 14m 원본 분석 전용 자료

**후속 보고 수령:** 댓글 6767739105에서 새 273xxx 실행의 Fusion 보류9틱·tilt2틱을 보고했다. [원문 발췌와 새 대응 시험](../integration_recovery_2026-11-10/README.md)을 따른다. 실제 원본은 이 작업공간에 없으며, 아래의 이전 721xxx 범위를 새 실행에 그대로 적용하지 않는다. 새 max_tilt=.05 시험의 감사 기준도 실제 실행값에 맞춘다. 기존 ZIP은 당시 준비 자료로 보존한다.

목표는 control bf12c9e의 AEB 14m에서 제동 중 응답이 빠진 원인이 tilt .02 초과인지 확인하는 것이다. 현재 작업공간에는 해당 원본이 없고, 이전에 받은 3개 bag metadata에도 `/planning/aeb_status`가 없다. 원본 없이 원인을 확정하지 않는다.

[분석 도구 ZIP](aeb_analysis_tools_20261110.zip) · [SHA-256](aeb_analysis_tools_20261110.zip.sha256). GitHub 로그인 후 Download raw file로 받는다. 압축을 새 폴더에 풀고 아래 스크립트를 사용한다. 다운로드 없이 저장소에서 RUN_AEB_ANALYSIS.sh를 받아 실행해도 동일하다.

## ZIP 없이 현재 노트북에서 준비

아래 블록은 브랜치를 전환하거나 기존 작업 파일을 교체하지 않고 실행기만 새 임시 파일에 저장한다. 마지막 줄의 bag 경로를 실제 경로로 바꾼다. 아직 원본이 없다면 먼저 아래 1번으로 작은 입력을 받는다.

```bash
bash <<'AEB_ANALYSIS_START'
set -e
cd ~/programming-project-troy
git fetch origin feat/yongjae-prototype-checkpoint
aeb_runner=$(mktemp /tmp/pp_aeb_analysis.XXXXXX.sh)
git show FETCH_HEAD:shared/aeb_analysis_2026-11-10/RUN_AEB_ANALYSIS.sh > "$aeb_runner"
bash "$aeb_runner" audit /실제/AEB14m/bag
AEB_ANALYSIS_START
```

## 필요한 원본

팀원이 공유한 **pp_share/pp_runs/integ/share_20261110_cap.tar.gz 중 AEB / S2 14m 실행**이다. 원본 아카이브를 풀고 metadata.yaml과 db3/mcap가 들어 있는 해당 실행 bag 폴더를 선택한다. 여러 실행을 한 폴더로 합치거나 S3/제안 방식 bag을 고르지 않는다.

필수 토픽은 `/ego/state`, `/planning/aeb_status`다. speed_requests/target_speed/system mode도 있으면 요청 누락과 정지를 대조할 수 있다. 기존 CSV/_look만 있고 Ego quaternion이 없으면 tilt를 확정할 수 없다.

## 1. 원본을 가진 쪽에서 작은 입력 ZIP 만들기

`/실제/AEB14m/bag`를 압축을 푼 해당 실행 bag 경로로 바꾼다. 팀원 작업본 경로는 보고된 ~/pp_integ이며 다르면 AEB_AUDIT_WORKSPACE를 바꾼다.

```bash
AEB_AUDIT_WORKSPACE="$HOME/pp_integ" P0_PYTHON=/usr/bin/python3 \
  bash RUN_AEB_ANALYSIS.sh export /실제/AEB14m/bag
```

완료 표시 **AEB_AUDIT_INPUT_READY**와 PACKAGE_ZIP 경로가 출력된다. 생성된 **aeb_audit_input.zip**을 사용자/분석 담당자에게 전달하면 된다. 영상·점군·GT는 제외하고 분석용 5개 토픽만 원본 CDR 바이트/기록 시각 그대로 새 SQLite bag에 복사한다. 필수 토픽이 없으면 READY ZIP을 만들지 않는다. 입력 ZIP은 분석 자료이며 해당 실행/출처의 진실성을 자동 인증하지 않는다.

내보내기 자체에는 ROS 메시지 역직렬화가 필요 없다. MCAP은 필요 시 분석 전용 임시 폴더에 mcap/lz4/zstandard를 설치하며 기존 Python 환경의 패키지를 교체하지 않는다. 이미 native rosbag2 MCAP 플러그인을 쓰려면 AEB_AUDIT_SKIP_PIP=1을 지정할 수 있다.

## 2. 원본 또는 작은 입력을 분석

현재 노트북의 기본 저장소 ~/programming-project-troy와 기존 CPU venv를 사용한다. 스크립트는 고정된 분석 소스만 새 ~/pp_notes/aeb_analysis_tools 폴더에 복사하고 해시를 검사한다. 기존 프로젝트 소스나 시험 코드를 복원/교체할 필요가 없다. 분석에는 기존 ROS install의 메시지 타입이 필요하다.

```bash
bash RUN_AEB_ANALYSIS.sh audit /실제/AEB14m/bag
```

작은 ZIP을 받았다면 압축을 풀고 그 안의 **bag 폴더**를 위 경로로 지정한다. 같은 원본의 보고된 정지721163/접촉721166 근방만 보려면 다음처럼 제한할 수 있다. 틱 번호가 다른 실행에는 이 범위를 그대로 적용하지 않는다.

```bash
bash RUN_AEB_ANALYSIS.sh audit /실제/AEB14m/bag --start-tick 721140 --end-tick 721180
```

다른 작업본/ROS Python이면 AEB_AUDIT_WORKSPACE와 P0_PYTHON을 지정한다. CARLA를 실행하거나 bag을 재생하지 않고 기록만 읽는다. 차량 제어 노드·제동 한계는 바꾸지 않는다.

분석 기본 한계는 max_tilt=0.02 rad, max_yaw_rate=0.05 rad/s다. 실제 실행 설정이 다르면 `--max-tilt`/`--max-yaw-rate`로 분석 기준을 맞춘다. 이는 차량 설정을 변경하는 옵션이 아니다.

## 3. 결과에서 확인할 것

REPORT_HTML·RESULT_DIR가 출력되며 ~/pp_notes/aeb_attitude_audit 아래 summary.json/index.html을 저장한다. **AEB_ATTITUDE_AUDIT_COMPLETE는 기록 분석 완료이며 tilt 원인 확정이나 주행 PASS가 아니다.**

- ego_tick_range가 해당 실행/범위를 포함하는지 확인한다. 범위 밖이면 INCONCLUSIVE다.
- 제동 중 누락한 각 tick의 AEB 모델 거부와 Ego 헤더가 일치해야 한다. 헤더 미기록·시각 불일치·충돌한 Ego 메시지는 근거로 쓰지 않는다.
- TILT_ONLY/YAW_ONLY/TILT_AND_YAW/한계 내/미기록을 구분한다. tilt가 한 tick에서 확인됐다고 전체 연속 누락을 모두 같은 원인으로 단정하지 않는다.
- all_AEB_status_reasons_in_range도 확인한다. 기한 초과·입력 품질 거부라면 모델 자세 원인과 분리한다.
- 보고된 차량 정지 후 아이 접촉 시점은 별도 팀 기록이다. 이 분석 묶음만으로 충돌 시점을 독립 검증했다고 설명하지 않는다.

생성된 **summary.json과 index.html**, 가능하면 원본에서 추출한 aeb_audit_input.zip을 보내면 원인과 발표용 설명을 확인할 수 있다. 아직 원본이 없다면 먼저 1번의 작은 입력 추출을 진행한다.

## 준비 상태

분석 소스는 **42f5b1c9eee3809de8b330e45f614a5405162398**로 고정한다. 합성 기록 8개 검사, SQLite/MCAP 원본 바이트 보존, 실행기 export→audit와 기존 작업본 보존을 확인했다. [검증 기록](VERIFICATION.json)과 [묶음 명세](MANIFEST.json)에 근거를 저장했다. 차량 시험 소스 37bd81f와 control bf12c9e는 그대로이며, 실제 AEB 14m 원인 분석은 원본 수령 후 진행한다.
