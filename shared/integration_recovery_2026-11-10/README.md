# 11/10 실제 LiDAR·AEB 결과 대응 시험

대상은 [댓글 6767739105](https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6767739105)이다. control **bf12c9e**, 이전 trial **37bd81f**에서 보고된 현상을 재현한 수정 시험을 준비했다. 새 실행 소스는 **490797adc00d41da5b64b7ca03b48ee6fe35d556**다. 현재 문서와 검증은 합성 입력 기준이며 팀원의 새 CARLA 결과는 대기 중이다.

## 1. 보고된 원인과 수정

| 요청 | 준비한 수정 | 선택 범위 |
|---|---|---|
| 1. 정지 반동 −0.052m/s 이후 무효 정지 | Supervisor·Risk·AEB에서 −0.2~0m/s를 복사본의 0으로 처리, 원시 속도 진단 보존 | integration_recovery=true |
| 4-(b). 급제동 pitch | AEB max_tilt=0.05rad, 기존 max_yaw_rate=0.05 유지 | 같은 옵션의 AEB만. TTC·제동 정책 값은 유지 |
| 2. 승합차 뒷면·희박한 옆면 | 종방향 연결 간격 2.0m/횡방향 0.5m, 기존 길이 기준 또는 폭≥1m·높이≥1.2m·점≥6 뒷면 기준 | source=lidar와 같은 옵션 |
| 2. 먼 끝 추정·정지 판정 | s_end≥s_start+6m, 관측 먼 끝에 따라 늘고 줄지 않음. 가까운 끝·옆 중앙으로 정지 판정 | 6m는 관측 길이가 아닌 최소 길이 가정 |
| 4-(a). 위치 미확인 박스 때문에 틱 전체 보류 | 확인된 위치 발행, 유일하게 연결된 직전 위치는 속도0으로 유지, 이전 위치 없는 박스는 제외 | 같은 옵션의 부분 객체 Fusion |
| 3. 정지 확인 대기 중 ZoneInfo 누락 | 확인 전 후보도 cleared=false로 발행, 5틱 정지 확인 시 같은 ID 유지. 유효한 입력에서 후보0이면 빈 목록 발행 | 센서·TF·헤더 오류는 계속 발행 보류 |

표준 Object 메시지는 바꾸지 않았다. 위치 유지 객체에는 confidence=0·num_points=0으로 불확실성을 전달하고 `/perception/fusion_status`에 `position_unconfirmed_ids`, `velocity_unconfirmed_ids`, `last_position_stamp_ns`, 제외 박스 번호를 기록한다. 대응 필드가 있는 Object 환경에서는 해당 필드도 채운다. 유지한 위치를 새 관측으로 세거나 측정 시각·속도 근거를 갱신하지 않는다. 박스 연결이 모호하면 임의로 ID를 붙이지 않는다.

연결은 이전 3D 위치를 현재 카메라로 투영한 점이 실패 박스의 12px 여유 안에 유일하게 포함되는 조건이다. 이는 동일인 재식별 확정이 아닌 제한된 유지 모델이다. 급제동 중 빈 검출도 기존 max_gap_ticks=2 범위에서 불확실 객체로 유지하며, 빈 검출로 관측 시각·박스 시각을 갱신하지 않는다. 해당 박스가 계속 연결되는 동안에도 마지막 측정 시각은 그대로이며, 박스 연결이 끊기면 기존 tracker gap 기준에 따라 유지 근거를 폐기한다.

AEB의 불확실 객체는 `AEB_UNCONFIRMED_OBJECT_STOP` 정지 요청을 발행한다. Risk도 기존 불확실 보행자 정지 정책을 사용한다. 따라서 불확실성을 정상 속도로 바꾸지 않으며, 응답이 없는 상태와 구분한다. 헤더·센서·시간·모델 오류와 실제 estop은 이 처리가 우회하지 않는다.

새 AEB 결과에는 이 불확실 객체 보조 정지 정책이 포함되므로 발표 표에도 정책·버전을 표시한다. 기존 TTC 비교 결과와 새 회복 시험 결과를 같은 조건으로 합치지 않는다.

## 2. 설치와 검사

팀원의 기존 `~/pp_integ`에서 기존 실행을 종료하고 설치한다. [ZIP](integration_recovery_20261110.zip) · [SHA-256](integration_recovery_20261110.zip.sha256). 압축을 새 폴더에 풀고 실행한다.

```bash
INTEGRATION_WORKSPACE="$HOME/pp_integ" bash INSTALL_AND_CHECK.sh
```

다운로드 없이 설치하려면 다음 블록을 사용한다. 새 설치기는 기준 부모를 검사하고 기존 시험 파일을 백업하며, 보호된 원본을 강제 복원하지 않는다.

```bash
bash <<'PREPARE_INTEGRATION_RECOVERY'
set -e
cd "${INTEGRATION_WORKSPACE:-$HOME/pp_integ}"
recovery_rev=490797adc00d41da5b64b7ca03b48ee6fe35d556
git fetch origin "$recovery_rev"
recovery_installer=$(mktemp /tmp/pp_integration_recovery.XXXXXX.sh)
git show "${recovery_rev}:scripts/install_presentation_trials.sh" > "$recovery_installer"
bash "$recovery_installer" "$recovery_rev"
P0_PYTHON="${P0_PYTHON:-/usr/bin/python3}" bash scripts/run_integration_recovery_checks.sh
PREPARE_INTEGRATION_RECOVERY
```

완료 표시는 **PRESENTATION_FILES_READY → INTEGRATION_RECOVERY_CHECK_PASS**다. 순수 검사 26개와 실제 ROS 노드 검사 14개, 합계 40개이며 실제 CARLA 주행 PASS를 뜻하지 않는다. 출력된 summary.json/index.html과 로그를 보존한다. 기준 소스 차이로 중단되면 중단 메시지를 확인하고 실제 변경 파일을 대조한다.

## 3. 팀원 재시험

기존 전체 실행 명령·모델·conf 0.7·own·seed1·0.1배속 락스텝·도로 폭 인자는 보존하고 다음 값만 선택한다. 새 프로세스 시작 시 설정하며 실행 중 변경하지 않는다.

```text
진입점: bash scripts/run_presentation_trial.sh
p0_trial:=true response_grace:=true integration_recovery:=true
occlusion_creep:=true occluder_source:=lidar
```

1. **S3 / proposed / lidar:** 매 틱 ZoneInfo가 나오는지, 뒷면 후보가 확인되는지, 정지 반동 이후 영구 정지 없이 진행하는지 확인한다. 확정 전 후보도 가림 상한 계산에 들어가며, 움직이는 후보를 정지 차량으로 확정했다고 기록하지 않는다.
2. **S2 14m / AEB / map:** `method:=aeb occluder_source:=map`으로 바꾼다. 새 누락 틱, 부분 객체·정지 요청, pitch, latch·충돌 시점을 비교한다. 기존 제동·거리 설정은 유지한다.
3. **S2 14m / proposed**, 이후 **R1/R2 / lidar:** 보행자 정지 우선, 응답 누락 횟수, 지도 대비 후보 좌표를 확인한다. 6m 추정 끝과 실제 관측 끝을 구분한다.

비교용 이전 동작은 `integration_recovery:=false`다. 기본값도 false이므로 같은 코드에서 이전 모듈·속도 허용값·AEB 기울기 한계·LiDAR 확정 대기 방식을 선택할 수 있다. 구 버전 37bd81f와 새 버전 결과는 별도 행으로 남긴다.

`/planning/occluder_status`, `/perception/fusion_status`, `/planning/aeb_status`, `/planning/risk_status`, `/system/supervisor_response_grace`, `/ego/state`, `/perception/objects`, 요청·목표속도·mode와 LiDAR/TF를 기존 녹화에 포함한다. [기존 기록 스크립트](https://github.com/yjl78963/programming-project-troy/blob/a080bcb7c5c4d152a656ec7060406c7a0c2add8d/shared/presentation_2026-11-12/RECORD_DIAGNOSTICS.sh)를 쓰는 경우 RECORD_OCCLUDER_RAW=1과 동일 ROS_DOMAIN_ID를 사용한다.

## 4. AEB 원인 기록 갱신

팀원 재녹화에서는 273059~273069의 11틱 중 **Fusion 객체 보류 9틱, tilt 거부 2틱**으로 보고됐다. tilt 두 틱은 pitch 0.0303/0.0258rad, TILT_ONLY이며 yaw_rate<0.005다. 차량 정지는 273066~67, latch 273069, 충돌 이벤트 273070으로 보고됐다. 이전 721xxx 실행과 틱을 혼합하지 않는다.

원본과 팀원 감사 JSON은 이 작업공간에서 직접 읽지 않았다. [팀원 보고 원문과 발췌](TEAM_REPORTED_FINDINGS.json)로 기록하며, tilt만을 전체 누락 원인으로 설명하지 않는다. 원본 경로는 `pp_runs/integ/share_20261110_lidar.tar`와 `pp_runs/integ/share_20261110_aeb_audit.tar`다. 새 기준 AEB 분석에는 `--max-tilt 0.05 --max-yaw-rate 0.05`를 사용하고, 기존 .02 실행 감사는 실제 기존 값을 유지한다.

새 기능의 일반 도로 안전성·실시간 20Hz·실제 S3 완주·S2 충돌 방지 목표는 이 합성 검증으로 확정하지 않는다. 유지 위치·뒷면 형상·최소 길이에는 명시된 모델 가정이 있으며 실제 녹화·재시험으로 확인한다. 다음 결과는 [입력표](RESULTS.csv)에 기록하고 [검증 기록](VERIFICATION.json)과 같은 소스인지 함께 확인한다.
