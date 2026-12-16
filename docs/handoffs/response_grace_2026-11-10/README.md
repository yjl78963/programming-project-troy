# Supervisor 일시 누락 복구 — 팀원 통합 재시험 전달본

**11/10 저녁 새 요청:** 크리프/LiDAR 추가 설치·실행과 최신 11개 결과는 [공유 폴더](../../../shared/presentation_2026-11-12/README.md)를 따른다. 아래는 이전 4bd1995 전달 기록이다. 새 후보 trial은 37bd81f다.

최신 공유 위치: [shared/presentation_2026-11-12](../../../shared/presentation_2026-11-12/README.md). ZIP과 실행 방법뿐 아니라 발표 전 남은 작업·결과 검토·버전 고정 양식·발표 초안을 같은 폴더에 모았다.

다운로드: [팀원 전달 ZIP](../response_grace_handoff_20261110.zip) · [SHA-256](../response_grace_handoff_20261110.zip.sha256). GitHub 파일 화면에서는 Download raw file로 저장한다.

사용자 확인: **팀원이 이미 CARLA 전체 폐루프가 동작한 기존 통합 환경에서 실행**한다. 현재 사용자 노트북의 합성 검사는 완료했으며 노트북 CARLA 설치를 선행 작업으로 추가하지 않는다. 이 자료는 저장·전달용이고 팀원에게 자동 발송하지 않았다.

## 검증한 버전과 범위

- trial 커밋: `4bd1995bab3876cacdfa900346823d64dbd128b1`. 문서가 갱신돼도 실행 소스는 이 커밋으로 고정한다.
- control 관측 기준: `622932216002fd72b6b7cc7a9f5217ecc86e65bb`. f049 이후 시나리오만 바뀌어 기존 제공자/launch 해시 검증을 유지한다. 제공자/launch가 추가 변경됐다면 설치기는 중단하고 차이를 검토해야 한다.
- 사용자 노트북 보고서: ROS **20/20 PASS**, HTML/JSON 정확히 일치, 소스 20개 해시 확인. Supervisor/checker 두 주석 차이는 이미 검토한 변형이다.
- 실제 AEB/Health/Zone/Supervisor 연결에서 첫 관측 보류 틱 급정지 → 다음 TTC 응답 급정지 유지 → 정상 응답 복귀를 확인했다. 순수 로직 16개·기존 회귀 48개는 별도 클라우드 검증 기록이다.
- 실제 Fusion/C3/CARLA의 새 정지·복귀·제동 거리 결과는 아직 미수신이다. AEB 14m 충돌이 해결됐거나 S7 양보 해제가 완료됐다고 해석하지 않는다.

## 1. 기존 통합 작업본에 추가 설치하고 검사

압축을 푼 폴더에서 실행한다. 기본 통합 경로는 팀원이 보고한 `~/pp_integ`이며, 다르면 INTEGRATION_WORKSPACE를 바꾼다.

```bash
INTEGRATION_WORKSPACE="$HOME/pp_integ" bash INSTALL_AND_CHECK.sh
```

설치기는 부모 코드·제공자·launch를 검사하고 기존 trial 파일은 백업한다. checkout/reset/merge나 인터페이스 재빌드를 하지 않는다. 기본 검사 Python은 /usr/bin/python3, 필요하면 P0_PYTHON/PRESENTATION_PYTHON으로 기존 검증 환경을 지정한다. 사전검사는 domain 89/localhost이며 같은 domain의 다른 시험을 종료한 뒤 실행한다.

필수 완료 표시: `PRESENTATION_FILES_READY` 후 `SUPERVISOR_RESPONSE_GRACE_CHECK_PASS`. 결과 HTML·summary와 BACKUP_DIR의 installation.json을 보존한다. 설치가 중단되면 원본 파일을 강제로 복원하지 않고 오류와 차이를 확인한다.

## 2. 첫 실제 시험은 S3 / proposed

기존 성공한 **전체 실행 명령**의 scenario/method만 아래 시험표에 맞추고 `response_grace:=true`를 한 번 지정한다. `p0_trial:=true conf:=0.7 realtime:=true realtime_rate:=0.1`과 기존 controller·half·model·seed·락스텝 등 나머지 인자를 유지한다. 아래는 변경해야 할 핵심 선택값이며, 기존 전체 명령의 나머지 인자를 생략해 기본값으로 대체하지 않는다.

```text
진입점: bash scripts/run_presentation_trial.sh
mode:=carla method:=proposed p0_trial:=true response_grace:=true
conf:=0.7 realtime:=true realtime_rate:=0.1
scenario:=$PWD/scenarios/s3_occlusion_only.yaml
```

새 정책을 선택한 실행 중 다음 파라미터가 10과 0.5인지 확인한다. `response_grace:=false`인 기존 정책에는 이 파라미터가 없다.

```bash
ros2 param get /supervisor response_grace_ticks
ros2 param get /supervisor response_grace_seconds
```

## 3. 진단을 따로 기록하고 같은 조건으로 비교

각 실행 전 **별도 터미널**에서 이 전달 폴더의 관측 스크립트를 시작한다. 기본 domain 42/localhost는 기존 전체 실행과 동일하다. 다른 domain을 사용한다면 양쪽 터미널에 같은 ROS_DOMAIN_ID를 지정한다.

```bash
INTEGRATION_WORKSPACE="$HOME/pp_integ" bash RECORD_DIAGNOSTICS.sh S3_proposed_grace_on
```

그 다음 기존 전체 실행 명령을 시작하고, 시험이 끝나면 기록 터미널의 Ctrl+C로 bag을 마감한다. 이 스크립트는 센서/제어 입력을 발행하지 않는다. 기존 CSV·로그·녹화본 수집도 유지한다. 새 `/system/supervisor_response_grace`는 기존 CSV에 자동 포함되지 않으므로 이 bag이 필요하다. TRACE_DIR와 실행한 전체 명령을 함께 보관한다.

| 순서 | 시나리오 파일 | 방식 | 이번 확인 |
|---|---|---|---|
| 1 | s3_occlusion_only.yaml | proposed | 단발 배경 보류 후 INPUT_MISSING 영구 정지가 사라지고 다시 진행하는지 |
| 2 | s2_parked_crossing_d4.5m.yaml | proposed | 첫 관측 보류 뒤 실제 risk 판단으로 복귀하는지, 정지 원인은 무엇인지 |
| 3 | s2_parked_crossing_d14m.yaml | proposed | 같은 복귀·정지 원인과 아이 관측/소실 구간 확인 |
| 4–6 | 위 세 시나리오 | aeb | AEB 응답 누락 복구와 TTC 급정지를 구분. 충돌 회피 성공은 실제 결과로 별도 판정 |

동일 조건의 `response_grace:=false` 결과와 비교한다. 이전 d08ad58 자료는 scenario 해시·seed·controller·half·conf·속도 조건이 모두 같을 때 기존 정책 자료로 재사용할 수 있다. 조건이 다르면 false를 별도 실행한다. fixed_slow의 기존 결과를 새 방식의 성공 근거로 사용하지 않는다.

## 판정과 전달할 결과

1. 누락 1–10틱 동안 target=0/emergency=true와 INPUT_MISSING_GRACE를 확인한다. 임시 정지는 NORMAL/SCHOOL_ZONE 모드를 유지하므로 mode만 보고 움직임을 판정하지 않는다.
2. 다음 신선한 응답에서 RESPONSE_RECOVERED가 나와도, 그 응답이 TTC/보행자 정지라면 계속 급정지해야 한다. 복귀를 무조건 재가속으로 해석하지 않는다.
3. 11번째 누락 또는 sim 시간 한계 초과는 INPUT_MISSING_LATCH와 지속 latch여야 한다. health/zone 이상·estop은 기존 정지 규칙을 유지한다. 실제 보행자 장면에서 긴 누락을 인위적으로 만들지는 않는다. 이 경계는 합성 검사에서 검증했다.
4. S3 실제 통과, S2 실제 정지·재출발 여부, 최소 거리·충돌 여부는 CSV/영상으로 기록한다. 기존 S2의 INPUT_MISSING 정지를 PEDESTRIAN_YIELD 성공으로 보고하지 않는다.

`RESULTS.csv`에 전체 명령, 조건·정지 원인·누락/복귀 틱, CSV/bag/영상 경로를 채운다. 먼저 S3 proposed 한 건의 설치 기록·HTML/summary·전체 명령·CSV/진단 bag·영상 결과를 확인하고 나머지 시험으로 진행하면 된다. 가능하면 11/11 오전 결과를 확보한다. B(관측 중 양보 해제)·C(곡선 AEB 모델)는 11/13 이후 범위다.
