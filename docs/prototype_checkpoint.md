# 이용재 프로토타입 체크포인트 재현

> 아래는 2026-11-05 공유 코드의 합성 재현 범위다. 이후 사용자 노트북의 원본 자료 처리와 D44 완료 현황은 [2026-11-08 마감 기록](status_2026-11-08.md), 팀원 통합 요청은 [아침 작업 목록](plans/2026-11-08-morning.md)을 따른다. 후속 진단 구현 전체가 이 PR에 포함됐다는 뜻은 아니다.

최신 원격 main `b3a2a26`을 확인하고 이용재의 기존 개발 결과를 별도 브랜치에 합친 기록이다.
팀원의 README·공동 합의서·브리지/검출 코드·메시지·64채널 센서 설정을 보존한다.
공동 원본은 [interface_agreement.md](interface_agreement.md), 구현 대조·추가 제안은 [interfaces.md](interfaces.md)다.

## 구현 범위

- pp_tracking: person 거리 모델, map 위치·속도 추적, ROS 입력 결합·진단.
- pp_planning: 구역/지도 기반 가림, 보행자·위험 판단, Supervisor 방식 선택·기한·MRM/MRC·리셋.
- pp_safety: HealthMonitor와 반응형 AEB 코어·ROS 노드.
- pp_eval: 검출/주행 지표, bag/JSON 평가, 그래프. 현재 소스 라이브러리이며 ROS 패키지는 아니다.
- 파이프라인·bag 왕복·입력 재계산·별도 5프로세스·입력 점검·MCAP 준비는 합성 자료로 검사한다.

2026-11-05 이 체크포인트 검증 당시에는 원본 MCAP이 미수신이었고 실제 검출·거리·속도 정확도, 실측 처리 시간, CARLA 폐루프 제동 성능은 평가 대기였다. 이후 노트북의 녹화 입력 처리·검출 평가·D44 진단 보고는 위 마감 기록에 분리했다. 이 합성 재현 명령으로 그 후속 결과를 재현했다고 주장하지 않는다.
Fusion의 실제 지면/발 조건과 Risk의 법규/도로 문맥 provider는 일반 실행에서 연결되지 않았다.
차량 추적·센서 기반 가림·실제 선통과 속도 선택은 후속 작업이다.

## 환경과 선택 빌드

Ubuntu 22.04 / ROS 2 Humble / Python 3.10을 사용한다. 아래 합성 재현에는 CARLA 서버·GPU·모델 가중치가 필요하지 않다.
기존 ROS Humble 설치는 [setup.md](setup.md)를 따른다.

```bash
sudo apt-get update
sudo apt-get install -y python3-colcon-common-extensions python3-matplotlib python3-yaml   ros-humble-rosbag2-storage-mcap ros-humble-tf2-ros ros-humble-diagnostic-msgs

git clone --branch feat/yongjae-prototype-checkpoint   https://github.com/yjl78963/programming-project-troy.git programming-project-troy-checkpoint
cd programming-project-troy-checkpoint
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to pp_bringup pp_tracking pp_planning pp_safety
source install/setup.bash
```

`--packages-up-to`가 pp_msgs·pp_bridge·pp_detection 의존성까지 포함해 총 7개 ROS 패키지를 빌드한다.
bringup만 선택하고 의존 패키지를 생략하면 새 clone에서는 빌드에 실패한다.
pp_eval의 ROS 패키지화는 후속 작업이다. 아래 평가 스크립트가 저장소의 src/pp_eval을 sys.path에 추가하므로
pip 설치나 수동 PYTHONPATH 설정 없이 저장소 루트에서 `/usr/bin/python3 scripts/...`로 실행한다.
bag 평가는 ROS overlay와 rosbag2_py·PyYAML, 그래프는 matplotlib을 사용한다. JSON/지표 코어는 ROS 노드 실행을 요구하지 않는다.

## 기존 검사를 한 번에 재현

```bash
bash scripts/check_prototype_checkpoint.sh
```

기존 검사 21개 묶음을 순차 실행한다. 성공 시 `PROTOTYPE_CHECKPOINT_CHECK_PASS`, `RESULT_DIR=...`가 출력된다.
기본 결과 위치는 `~/pp_notes/checkpoint/prototype_*`이며 summary.json에 환경·명령·소스 SHA256·성공/실패/미실행을 기록한다.
Git 메타데이터를 직접 읽을 수 없는 컨테이너에서는 code_commit이 null일 수 있으므로 호스트 커밋·미커밋 여부를 별도 기록한다.
이번 새 실행의 기록은 [results/prototype_checkpoint_2026-11-05.json](results/prototype_checkpoint_2026-11-05.json)에 추가한다.
기존 cloud JSON은 당시 기록이며, 사용자 화면 보고와 새 실행을 구분한다. 누적 코어 검사 개수를 서로 더해 독립 시험 개수로 해석하지 않는다.

개별 실행 예:

```bash
bash scripts/check_fusion_tracking_core.sh   # 누적 코어 220개
bash scripts/check_aeb_core.sh               # AEB 코어 25개
bash scripts/check_pipeline_ros.sh           # 합성 전체 ROS 경로
bash scripts/check_bag_roundtrip.sh          # 뒤 두 검사의 합성 원본 bag 생성
bash scripts/check_bag_recompute.sh
bash scripts/check_multiprocess.sh
bash scripts/check_mcap_reader.sh --self-check
```

묶음 검사는 매번 새 디렉터리에 합성 bag을 생성하고 그 폴더를 입력 점검에 명시한다.
수동 입력 점검은 `bash scripts/check_bag_input_audit.sh --self-check --source-notes "$HOME/pp_notes/day7"`로
앞서 생성한 bag 왕복 결과를 선택한다. MCAP 준비 통과는 외부 녹화본 평가를 뜻하지 않는다.

## 스텁 실행과 개발 노드 기동

기존 `s2.launch.py`는 기본 use_stub=true이며 브리지·고정 속도 스텁 및 선택적 YOLO를 기동한다.
새 Fusion·Risk·Health·Supervisor를 자동으로 기동하는 launch가 아니다. 기존 연구실 PC 실행 명령은 README/setup에 보존한다.

각 터미널에서 저장소 루트로 이동하고 `/opt/ros/humble/setup.bash`와 `install/setup.bash`를 source한 뒤
아래 명령 중 하나를 실행한다. 이 명령은 노드 기동·입력 대기용이며 CARLA 전체 연동 성공을 뜻하지 않는다.

```bash
ros2 run pp_tracking fusion_tracker --ros-args --params-file src/pp_bringup/config/fusion_tracker.yaml
ros2 run pp_planning zone_manager --ros-args --params-file src/pp_bringup/config/zone_manager.yaml
ros2 run pp_planning risk_evaluator --ros-args --params-file src/pp_bringup/config/risk_evaluator.yaml
ros2 run pp_safety health_monitor --ros-args -p use_sim_time:=true
ros2 run pp_planning supervisor --ros-args --params-file src/pp_bringup/config/supervisor.yaml
# AEB 방식에서 Risk 대신 사용; Supervisor method=aeb도 함께 선택한다.
ros2 run pp_safety aeb_baseline --ros-args --params-file src/pp_bringup/config/aeb_baseline.yaml
```

Fusion/Risk의 미연결 provider는 위 YAML로 활성화되지 않는다. 합성 검사가 주입한 평면·발/법규 조건을 운용 사실로 사용하지 않는다.
실제 CARLA 연결 시 스텁과 Supervisor의 동시 발행을 피하도록 use_stub=false가 필요하지만,
현재 체크포인트에서는 provider·전체 기동·차량 동역학을 포함한 폐루프 실행을 검증하지 않았다.

## 평가 도구와 원본 수신 후 작업

```bash
/usr/bin/python3 scripts/evaluate_driving_json.py --input /경로/comparison_input.json
/usr/bin/python3 scripts/evaluate_detection_bag.py --help
/usr/bin/python3 scripts/convert_driving_bags.py --help
```

비교 JSON은 제안/AEB/고정 서행 각각의 자료를 요구한다. 하나의 주행 궤적을 세 방식 결과로 복제하지 않는다.
기존 S2 d8m/d25m/F1 폴더는 다른 입력 조건이며 세 방식의 제동 비교 녹화본이 아니다.
원본 MCAP에는 검출 출력이 없으므로 모델을 실행하고 출력·GT의 대응과 가시성 생성 조건을 확인한 뒤 검출 지표를 산출한다.
GT는 평가 전용이다. 제공되지 않은 정지 여유·호스트 처리 시간·충돌 완전성은 UNKNOWN/null로 유지한다.

지금 팀원에게 [원본 자료 요청](mcap_data_request.txt)을 전달하고, 우선 d25m 폴더 전체를 받는다.
노트북에서 파일을 `~/pp_bags/20261103_S2_d25m_vp2_seed1/`에 둔 후:

```bash
bash scripts/check_mcap_reader.sh --bag "$HOME/pp_bags/20261103_S2_d25m_vp2_seed1"
# 기대: MCAP_SAMPLE_READ_PASS (Ego/Clock/GT/이벤트 읽기·시각 대응)
bash scripts/check_bag_input_audit.sh --bag "$HOME/pp_bags/20261103_S2_d25m_vp2_seed1"
# 통과 또는 명시된 입력 이슈를 기록한다. 실제 모델 정확도는 별도 평가다.
```

11/3 샘플과 현재 64채널 설정을 혼동하지 않고 받은 meta.yaml·CameraInfo·TF·커밋을 기록한다.
이 두 원본 검사와 실제 YOLO·정확도·폐루프 시험은 자료/환경 수신 후 실행할 항목이다.

## 포함·제외 결정

소스·설정·기존 검사·실행 설명·소용량 검증 기록을 포함한다. 새 ROS 패키지의 package.xml/setup.py/setup.cfg/resource를 함께 포함한다.
검사 간 import를 확인해 check_*.py/sh, publish_test_inputs.py, 평가 CLI, fastdds_local.xml을 유지한다.
fastdds_local.xml은 멀티프로세스 검사가 실제 호출하는 loopback 전송 프로파일이다.

다음 8개 로컬 도구는 원본 작업 폴더와 사전 백업에 보존하며 이번 브랜치에 추가하지 않는다.

| 도구 | 호출 관계·제외 이유 |
|---|---|
| register_health.py | health 실행 항목/의존성 등록은 현재 package 메타데이터에 반영됨. 공유 실행/검사에서 호출하지 않음 |
| register_supervisor.py | 동일하게 Supervisor 등록 완료. 현재 검사에서 호출하지 않음 |
| register_zone.py | ZoneManager 등록 완료. 현재 검사에서 호출하지 않음 |
| register_aeb.py | AEB 등록 완료. 제외 대상 continue_aeb_ros_stage.sh만 경로를 참조하며 실제 검사에서 호출하지 않음 |
| prepare_fusion_ros.py | Fusion 메타데이터 생성/추가 결과가 소스로 포함됨. 재적용 불필요; 현재 검사에서 호출하지 않음 |
| prepare_risk_ros.py | Risk 등록·후방 가림 패치가 이미 소스에 반영됨. 반복 소스 패치 도구이므로 제외 |
| upgrade_zone_info.py | 기존 버전 문자열을 찾아 메타데이터/코드를 바꾸는 일회성 이전 도구. 현재 ZoneInfo 등록·후방/late 처리 반영됨 |
| continue_aeb_ros_stage.sh | 옛 저장 보고서 확인/복구 절차. 현재 소스를 재실행하는 check_aeb_ros.sh를 사용 |

과거 devlog의 도구 언급은 당시 절차 기록으로 보존하며 현재 재현 절차는 이 문서를 따른다.
build/install/log/__pycache__/*.egg-info, 원본 bag, 모델 가중치, 대형/임시 결과는 제외한다.
기존 검증·사용자 보고 JSON 26개는 수정하지 않고 각각의 출처를 유지한다. 새 실행 요약만 별도로 추가한다.
