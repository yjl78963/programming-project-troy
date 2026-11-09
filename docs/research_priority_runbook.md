# 우선 작업 1·2: 연구실 설치 확인 → 기준 A AEB 회귀

대상은 control `f0494ebe`와 PR #3이 빌드된 연구실 통합 저장소다. 오늘(11/09) 사전검사를 끝내고, 11/10 오전 실제 기준 A의 정지 시작·출발·아이 앞 제동을 먼저 확인한다. 노트북 CPU 검출 준비는 이 작업의 선행 조건이 아니다.

현재 사용자 노트북은 **AEB·P0 13/13 확인 완료**다. [검증 기록](results/day51_p0_aeb_user_report.json). 아래 사전검사는 연구실 통합 PC에서 실행하며, 현재 노트북 작업본에 적용하는 명령과 구분한다.

| 실행 위치 | 확인된 상태 | 다음 작업 |
|---|---|---|
| 사용자 노트북 | AEB 합성 13개 PASS, 기존 D44 Fusion 보존 | 결과와 검증 커밋을 인계 |
| 연구실 통합 PC | C3/P0 S2·S5·S6 정지 성공의 사용자 전달 보고. 새 수정 적용 후 결과는 미수신 | 전체 사전검사 → 실제 AEB 회귀 |

## 1. 지금 실행할 사전검사

기존 통합·브리지·시험 노드를 종료한다. 검증 커밋의 `install_presentation_trials.sh`로 추가 파일을 설치한 뒤 실행한다. installer가 원본 불일치를 보고하면 해당 경로와 출력을 보존한다. 원본을 덮어쓰거나 해시를 바꿔 우회하지 않는다.

```bash
cd ~/programming-project-troy
bash scripts/run_research_priority_checks.sh
```

실행기는 domain 89/localhost에서 다음 순서로 확인한다.

1. 현재 control/부모 코드·AEB YAML 해시와 Python 모듈의 실제 로딩 경로.
2. **AEB·P0·Health·Zone ROS 13개**. 실패하면 여기서 종료한다.
3. 양보 로직 14개·범위 로직 8개·후속 ROS 연결 4개.
4. 실행 전후 소스 보존과 각 단계 summary/로그 연결.

통과 표시는 **`RESEARCH_PRIORITY_CHECK_PASS`**다. 결과는 `~/pp_notes/research_priority/research_priority_*/index.html`, `summary.json`에 모이며 단계별 로그와 하위 결과 폴더를 포함한다. 최상위 HTML/summary와 마지막 출력을 공유한다. 기존 `PRESENTATION_FIXES_CHECK_PASS`는 후속 양보/Fusion 검사 표시이며, 새 묶음은 그 앞에 AEB 검사까지 포함한다.

이 명령은 합성 입력 시험이다. C3 추론이나 CARLA·차량 동작을 시작하지 않는다. 통과 뒤 실제 AEB 회귀를 별도로 수행한다.

설치 시 `MISSING_OR_SYMLINK`로 integ.launch/context/risk_ctx/fusion_ctx 4개와 `SOURCE_CHANGED:fusion_node.py`가 함께 나오면 현재 작업본이 연구실 기준과 맞지 않는 상태다. 누락과 심볼릭 링크는 이 오류 코드만으로 구분할 수 없다. 그 중단은 파일 쓰기 전이며 AEB 실행 실패가 아니다. 노트북의 D44 Fusion을 연구실 기본본으로 강제로 되돌리거나 4개 파일만 임의로 복사해 우회하지 않는다. 연구실 통합 저장소에서 확인하고 진행한다.

## 2. 실제 기준 A 시험 카드

연구실에서 이미 성공한 시나리오·seed·controller·realtime/half·검출 conf 설정을 보존한다. 기존 전체 실행 진입점은 `bash scripts/run_presentation_trial.sh`를 사용하고 **method:=aeb, p0_trial:=true, mode:=carla**를 선택한다. 기존에 성공한 나머지 인자를 함께 전달한다. 이 단계에서는 conf·a_brake를 새로 조정하지 않는다.

아래는 AEB를 선택하는 데 필요한 기본 인자다. 실제 연구실에서 성공한 전체 명령의 scenario/controller/realtime/realtime_rate/half/conf 값을 함께 전달해야 한다. bare 명령의 기본값으로 기존 성공 조건을 대체하지 않는다. 특히 현재 보고된 conf=0.7과 기본 YAML의 0.6을 구분하고, AEB 회귀와 conf 0.6 배경 박스 시험을 나눠 기록한다.

```bash
bash scripts/run_presentation_trial.sh mode:=carla method:=aeb p0_trial:=true
```

이 명령과 사전검사를 동시에 실행하지 않는다. 별도 기존 AEB/Health/Zone/Supervisor도 중복 실행하지 않는다.

| 확인 항목 | 통과 증거 |
|---|---|
| 실제 AEB·P0 선택 | `/supervisor`의 method=aeb, startup_ready_ticks=3, `/aeb_baseline`의 ego_speed_negative_tolerance=0.05 |
| 미세 음수 보정 | 원본 Ego의 raw speed를 보존하고 `/planning/aeb_ego_speed_normalization`의 같은 tick/stamp에서 used_speed=0.0 확인 |
| 정지 시작·출발 | 준비 중 target=0/emergency=false, 준비 완료 다음 tick 이후 정상 목표가 생기며 Ego가 실제 전진 |
| 아이 앞 제동 | AEB_TTC 요청 → 같은 tick/stamp의 target=0/emergency=true 전달, 실제 Ego 감속·정지와 영상 확인 |
| 오류 처리 유지 | 입력 손실·역주행 등 합성 검사 거부 규칙이 유지됨. 실제 시연의 MRM/latch가 있으면 이유를 보존 |

원본 속도가 정확히 -0.0인 경우 기존 수치 비교에서도 0과 같지만 새 adapter는 부호까지 +0으로 정규화한다. 작은 음수가 화면에서 -0.0으로 반올림된 경우와 구분해 raw 진단을 확인한다. 해당 실행에 음수 입력이 없으면 실제 음수 보정 경로는 '미관측'으로 기록한다. 숫자를 만들어 통과 처리하지 않는다.

## 3. 시험 중 저장할 자료

같은 ROS_DOMAIN_ID/localhost 설정에서, 시뮬레이션 시작 전에 별도 터미널의 기존 관측기를 시작한다. 입력/목표를 발행하는 노드는 추가하지 않는다.

```bash
source /opt/ros/humble/setup.bash
cd ~/programming-project-troy
source install/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export ROS_LOCALHOST_ONLY=1
mkdir -p "$HOME/pp_notes/research_aeb"
aeb_csv=$(mktemp "$HOME/pp_notes/research_aeb/aeb_S2.XXXXXX.csv")
printf 'AEB_CSV=%s\n' "$aeb_csv"
ros2 run pp_integration integ_watch --ros-args -p use_sim_time:=true -p "csv:=$aeb_csv"
```

이 관측기는 GT가 있으면 평가용 열에 읽어 저장하지만 판단 입력으로 발행하지 않는다. 기본 idle 종료는 마지막 Ego 이후 5초이므로 시뮬레이션이 끝나면 CSV가 저장된다. 실행 중 `ros2 topic echo /planning/aeb_ego_speed_normalization`으로 원값/보정값 진단을 확인하고 출력도 보존한다. 진단은 사건 시 발행하므로 시작 전에 구독해야 최초 tick을 받을 수 있다.

동작 중 파라미터 선택은 다음 읽기 명령으로 확인한다.

```bash
ros2 param get /supervisor method
ros2 param get /supervisor startup_ready_ticks
ros2 param get /aeb_baseline ego_speed_negative_tolerance
```

추가로 시나리오/seed, 실제 실행 인자, 검출 모델·conf, controller, 적용 커밋/설치 기록, CSV·터미널 로그·영상 경로를 남긴다. CSV의 `ego_speed`, `aeb_v/aeb_reason`, `target_v/target_em`, `mode/mode_reason`을 같은 tick으로 대조한다. CSV는 반올림 열이 있으므로 미세 음수의 정확한 값은 정규화 진단과 원본 입력 기록으로 확인한다.

## 4. 완료와 다음 순서

- 준비 완료: 최상위 RESEARCH_PRIORITY_CHECK_PASS와 단계별 PASS가 모두 있다.
- 기준 A 현장 완료: 같은 설정에서 실제 출발·아이 앞 정지, 정상 헤더/tick 전달을 CSV/영상으로 확인했다. 음수 보정 경로는 관측 여부를 별도로 남긴다.
- 다음: conf 0.6의 원래 배경 박스가 범위 제외 조건에 해당하는지 확인 → S7의 1초 양보 해제·재출발 → 최종 비교 회귀와 시연 버전 확정.

현재 코드·합성 결과를 실제 연구실 제동 성공으로 표시하지 않는다. S1 횡단보도 문맥과 velocity_unknown·일반 부분 실패·제동 파라미터·처리량/QoS는 기존 범위 결정을 유지한다.
