# 이용재: S3 속도 상한 미리보기 A 구현·로컬 검증 (2026-11-17)

최신 요청의 첫 단계 A를 구현했다. 전방 40m의 속도 상한을 0.5m마다 확인하고 `sqrt(future_cap² + 2×1.5×거리)`의 최솟값으로 현재 목표를 낮춘다. `occlusion_preview:=true`로 선택하며 기본값은 false다. 현재 위치의 STOPPING_ENVELOPE 판정·보행자 양보·규칙 정지·입력 손실 대응은 바꾸지 않았다. B(정지 거리 허용 오차)와 크리프 속도 상향은 다음 작업이다.

**구현·순수 로직·실제 ROS 연결·원본 bag의 Risk 단계 재생은 검증했다. 실제 CARLA 주행의 급제동 0틱·감속 한계·충돌/범퍼 여유는 아직 미검증이다.** 로컬에 CARLA 서버 설치를 찾지 못했고 새 실행을 하지 않았다.

## 저장소와 보존

- 시작 셸 cwd는 기존 `/home/jaey/programming-project-troy`였고, 조회 후 모든 수정·빌드·검증은 `/home/jaey/programming-project-troy-reclone-20261117`에서 수행했다. 기존 폴더에서 pull/switch/reset하지 않았다.
- remote: `https://github.com/yjl78963/programming-project-troy.git`.
- 기준: `e4673b7d68496065e14f5c1126013873575ef5ea`, `feat/yongjae-prototype-checkpoint`. `git ls-remote`에서 원격 최신과 일치하며 추가 커밋 없음.
- 작업 브랜치: `feat/yongjae-s3-preview-20261117`. 커밋·push·PR 작성·메시지 발송 없음.
- `origin/feat/jaewon-control:docs/commit_map_20261116.md`로 cb15635→e4673b7, c322bd0→b9975a4, 490797a→d6c8dc3, 13c625d→dddc7a4를 대조했다.
- 기존의 세 파일 SHA 변경은 `aa6f5fae3082b3b33dc98022035066c6d2d7b0a5` 그대로다. commit 객체 존재를 확인했고, 시작 시 diff와 작업 후 diff의 byte 일치를 확인했다. **이것은 이번 신규 구현 실적에 포함하지 않는다.**
- AGENTS.md는 새 clone과 상위 경로에서 찾지 못했다. 기존 폴더의 작업 중 소스·자료는 보존했다.

## 최신 조회와 우선순위

Gmail의 `from:notifications@github.com programming-project-troy` 검색은 21개, 다음 페이지 없음. 최신 요청 메일 본문을 다시 읽고 GitHub 코멘트의 실제 작성자 `kkjjww62`와 대조했다. PR3은 CLOSED/미병합, 정식 리뷰 0개다. 직전 기록 대비 새 메일·코멘트·작업 브랜치 커밋을 발견하지 못했다. 원격 control head는 `ef5a29c7d65f34c6b2ca56e3decba2bac043d9ed`다.

| 순위 | 담당·미완료 작업 | 선정 이유·선행 관계 |
|---|---|---|
| 1 | 이용재 Risk: A 미리보기 | 최신 11/16 요청의 선행 단계. 제어 taper 뒤에도 접근 급제동 13틱. 이번 구현 대상 |
| 2 | 이용재 Risk: B 정지 거리 허용 오차 | 최신 순서 A→B. 기존 안전 판정 완화를 A와 구분해 검증해야 함 |
| 3 | 이용재 Risk: 크리프 속도 격자 | A/B 다음. 김재원의 2/3m 시나리오·횡오프셋·가림 없는 기준 시간 필요 |
| 4 | 이용재 Supervisor: 반복 누락 정책 D, 양보/AEB 후속 | 과거 발표 뒤 범위. 새 확정 기한 없음. S1 LiDAR 끝 정지 분석은 담당 경계 확인 필요 |

근거: [11/16 S3 요청](https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6916006715), [기존 Risk 담당 지정](https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6764116643), [D 후속](https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6762221968).

이미 구현된 LiDAR 발행 마감·AEB_STOPPED_HOLD·응답 누락 grace를 중복 구현하지 않았다. [이용재 최종 결과](https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6794927966)와 [팀원 재시험 확인](https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6796813142)이 근거다. AEB14는 응답 유지와 충돌 방지를 혼동하지 않았다. 팀원 최종 자료에도 정지 직후 접촉이 남는다.

## Drive 입력

요청한 lsf와 같은 config/shared-with-me 옵션의 recursive lsjson으로 pp_runs를 재조회했다. 직전 저장 목록과 이름·Size·ModTime이 같은 파일 56개이며 추가/변경/누락 0개다. 메타데이터 기준 비교이고 전체 내용 hash 비교는 아니다. rclone은 인증 설정 갱신 저장 오류를 냈으나 모든 목록·다운로드는 exit0으로 끝났다.

실제 내려받은 작업 입력은 아래 세 개뿐이다.

| 정확한 원격 경로 | 크기 / ModTime UTC | 사용 |
|---|---|---|
| `gdrive:pp_share/pp_runs/integ/share_20261111_replay.tar` | 4,748,974,080B / 2026-11-11T03:35:23.590Z | S3 원본 `closed_s3_prop_replay_det`와 version.txt만 추출. MD5 `47730a55e82442014969fc0f066a8e69`, 기존 저장소 다운로드 manifest와 일치 |
| `gdrive:pp_share/pp_runs/integ/share_20261111_csv.tar.gz` | 1,146,363B / 2026-11-11T13:38:18.472Z | `closed_s3_prop_cb1.csv`에서 접근 emergency 12틱을 재확인 |
| `gdrive:pp_share/pp_runs/integ/closed_s3_prop_taper.csv` | 108,882B / 2026-11-16T12:03:56.054Z | 접근 emergency 13틱을 재확인 |

로컬 raw 위치는 `/tmp/troy-s3-inputs/`다. 원본 bag을 저장소에 넣지 않았다. replay archive의 녹화는 control c322bd0 / trial 490797a이며 최신 cb1/taper 실행과 다르다. 최신 실행의 전체 bag은 조회 목록에서 발견하지 못했다. 영상·모델·무관한 bag은 다운로드하지 않았다.

## 신규 변경

- `occlusion_creep.py`: 검증된 PreviewPolicy, 미래 상한 샘플링과 현재 emergency 우선 유지. 입력 보류/규칙/보행자 처리는 기존 coordinator 뒤에서 최소값으로 결합한다. distance=0이면 기존 결과를 그대로 반환한다. 계산량을 최대400샘플로 제한한다.
- `presentation_creep_risk.py`: preview 파라미터·진단·런타임 변경 거부. route/tick 되감기 이후 coordinator를 다시 만들 때 선택된 preview 설정을 복원한다.
- `presentation_trial.launch.py`: `occlusion_preview` opt-in. creep=false에서도 preview를 독립 선택할 수 있고 기존 control launch hash guard는 유지한다.
- `test_occlusion_preview.py`: 수식·다중 후보·설정 경계·기존 emergency·입력 손실·보행자 우선 순수 검사.
- `check_occlusion_preview_ros.py`: 실제 Risk/Zone/Health/Supervisor 연결 검사.
- `replay_occlusion_preview.py`: 원본 ROS bag을 실제 Risk 두 노드에 전달해 off/on 비교. 기본 native 재생과 명시적인 header 동기 재생을 구분한다.

## 실제 실행한 검증

Ubuntu22.04.5 / ROS2 Humble / Python3.10.12. 새 clone에 pp_msgs/pp_tracking/pp_safety/pp_planning을 빌드했다. 별도 시험용 control 제공자는 b9975a4의 `src/pp_integration`을 `/tmp/troy-s3-runtime`에 추출해 사용했고 그 밖의 소스는 새 clone에서 import했다. pp_msgs 빌드가 미래 수정 시각에 대한 clock-skew 경고를 냈지만 4패키지가 모두 빌드됐고 이후 생성 메시지 import·실제 ROS 검사가 성공했다.

```bash
source /opt/ros/humble/setup.bash
export TROY_CONTROL_RUNTIME=/tmp/troy-s3-runtime
python3 - <<'PY'
import os, subprocess
from pathlib import Path
pin='b9975a494a58b2d9b42fc40c055ad3819501e2b8'
for name in subprocess.check_output(['git','ls-tree','-r','--name-only',pin,'--','src/pp_integration'],text=True).splitlines():
    path=Path(os.environ['TROY_CONTROL_RUNTIME'])/name
    path.parent.mkdir(parents=True,exist_ok=True)
    path.write_bytes(subprocess.check_output(['git','show',pin+':'+name]))
PY
colcon build --symlink-install --base-paths src \
  --packages-select pp_msgs pp_tracking pp_planning pp_safety
source install/setup.bash
export PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="$PWD/src/pp_planning:$PWD/src/pp_tracking:$PWD/src/pp_safety:/tmp/troy-s3-runtime/src/pp_integration:$PWD/scripts:${PYTHONPATH:-}"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=98 ROS_LOG_DIR=/tmp/troy-s3-ros-logs
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/scripts/fastdds_local.xml"
python3 -m unittest discover -s src/pp_planning/test -p 'test_occlusion*.py'
python3 -m unittest discover -s src/pp_planning/test -p test_risk_core.py
python3 -m unittest discover -s src/pp_planning/test -p test_risk_integration.py
python3 scripts/check_occlusion_preview_ros.py --output /tmp/troy-s3-results/ros.json
```

- 순수 검사 **52+20+20=92 PASS**. 그중 새 preview 검사는14개.
- 실제 ROS **7개 PASS**: preview 전달, off 기준선, 보행자 급정지, objects 누락, 현재 envelope emergency, 파라미터 고정, 되감기 후 설정 복원.
- launch 검사 **5개 PASS**: preview/creep 4조합과 잘못된 flag 거부. 초기 실행은 기본 `~/.ros/log` 쓰기 제한으로 중단됐고 ROS_LOG_DIR=/tmp 설정 후 재실행 성공했다.
- `git diff --check`, Python 구문·JSON 파싱, 기존3파일 SHA diff 보존 검사 PASS.

원본 `ros2 bag info`에서 2.5GiB·830ego틱을 확인했다. 기록된 ZoneInfo/ObjectArray는 Risk 단계의 입력으로 사용하고, 카메라·LiDAR 원본으로 HealthMonitor를 실제 실행했다. 기존 risk/target/control 출력은 재생 입력으로 사용하지 않았다. LiDAR/Fusion 자체를 다시 계산한 end-to-end 센서 재생은 아니다.

```bash
export ROS_DOMAIN_ID=99 ROS_LOG_DIR=/tmp/troy-s3-bag-logs
python3 scripts/replay_occlusion_preview.py \
  --bag /tmp/troy-s3-inputs/extracted/closed_s3_prop_replay_det \
  --output /새로운/출력/native --rate 5
python3 scripts/replay_occlusion_preview.py \
  --bag /tmp/troy-s3-inputs/extracted/closed_s3_prop_replay_det \
  --output /새로운/출력/synchronized --synchronized
```

최초 실행은 스크립트를 `/tmp/replay_occlusion_preview.py`에서 실행했고, 검증 후 같은 구현을 저장소 scripts에 보관했다. 실제 입력 경로·명령은 각 bag 결과의 command.json에 있다.

| 항목 | 원래 도착 순서(native) | 원본 CDR 틱별 동기 재생 |
|---|---|---|
| clock/ego/camera/LiDAR/zone_info/objects 수신 | 각830 | 각830 |
| route/zones 수신 | 각1 | 각1 |
| Health 정상 틱 | 830 | 830 |
| 기준판·수정판 요청 한 쌍 | 828/830 | **830/830**, 누락/중복0 |
| 낮아진 목표 속도 | 81틱 | 81틱 |
| 최초 낮아진 목표 | tick922, s6.139112m | 동일 |
| preview가 목표를 높인 틱 | 0 | 0 |
| 접근 구간 emergency | 기준13 / preview13 | 기준13 / preview13 |

native의 시작850·851 두 틱은 양쪽 모두 SUPERSEDED/WAIT 입력이었다. 이를 실패 결과 그대로 보존했다. 동기 재생은 같은 원본 CDR·헤더·clock을 유지하고, 입력 준비 후 ego를 전달해 전체830틱의 논리와 ROS 출력을 확인했다. 원래 DDS 수신 순서와 지연을 검증한 결과로 해석하지 않는다.

## 남은 사항

- A의 실제 CARLA 폐루프 기준은 미검증: S3 접근 emergency0, 감속≤3m/s², S2 proposed4.5/8/14m 충돌0·범퍼 여유≥2m. 현재 bag의 ego 궤적은 고정이므로 preview가 과거 속도를 바꾸거나 emergency13을 없애지는 않는다.
- B 거리 허용 오차, 크리프3m/s 실험은 이번 구현 범위에 넣지 않았다. 제어 taper는 김재원 구현을 재사용할 대상이다.
- 실제 주행 시 기존 성공한 control/seed1/conf0.7/0.1배속 설정에서 `p0_trial:=true response_grace:=true integration_recovery:=true occlusion_creep:=true occluder_source:=lidar occlusion_preview:=true`로 비교한다. 설치기는 새 작업 코드의 전달 방법·source manifest를 확인한 뒤 사용해야 한다. 이번에는 설치 manifest의 기존 안전 검사를 완화하지 않았다.

증거는 `results/occlusion_preview_20261117/`의 summary·틱별CSV·로그·소스manifest·조회 기록에 보존했다. raw bag·모델·인증 설정은 포함하지 않았다.

최종 진단 보완 후 재검사: `ros_final.json`, `bag_final/summary.json`, `*_unit.log`. 상한 진단은 같은 tick의 계산 결과만 표시하며 누락 틱에 이전 값을 붙이지 않는다.

게시 전 생성 CSV를 LF 줄바꿈으로 정리했으며, 모든 CSV 셀 값의 동일성을 확인했다. 재생기의 CSV 출력도 LF로 고정했다.
