# 스쿨존 가림 보행자 대응 저속 자율주행 (CARLA + ROS 2)

2026학년도 2학기 **프로그래밍 프로젝트**(충북대학교 지능로봇공학과) · 팀 **트로이**: 김재원(팀장), 이용재

불법 주정차 차량에 가려 보이지 않는 어린이에 미리 대비하는 L4 운용 개념의 저속 자율주행 시스템이다. CARLA 0.9.15 시뮬레이터와 ROS 2 Humble 위에서 인지(카메라 YOLO + LiDAR), 판단(가림 구간 선제 감속, 보행자 양보, 도로교통법 27조 규칙 정지), 제어(Stanley + 속도 프로파일)를 직접 구현했다. 스쿨존 30 km/h 상한은 어떤 경우에도 넘지 않는 것을 기본 조건으로 둔다.

| 항목 | 내용 |
| --- | --- |
| 제출 기준 | 2026-12-16 최종 자료 (결과 발표 2026-12-17) |
| 시뮬레이터 | CARLA 0.9.15, 동기 모드 Δt = 0.05 s (20 Hz), 락스텝 |
| 미들웨어 | ROS 2 Humble, rosbag2 (mcap) |
| 시연 | `python3 scripts/demo.py <번호>` 한 줄로 시나리오 실행 (7절) |
| 라이선스 | AGPL-3.0 (Ultralytics YOLO 사용, 13절) |

> 이 README는 12/16 기준으로 다시 썼다. 11월 계획 단계 README는 [`docs/archive/README_2026-11-10.md`](docs/archive/README_2026-11-10.md)에 그대로 남겼다.

---

## 목차

1. [왜 필요한가](#1-왜-필요한가)
2. [운행 설계 영역(ODD)](#2-운행-설계-영역odd)
3. [시나리오](#3-시나리오)
4. [시스템 구조](#4-시스템-구조)
5. [핵심 판단 방법](#5-핵심-판단-방법)
6. [설치](#6-설치)
7. [실행](#7-실행)
8. [결과](#8-결과)
9. [한계와 실패 사례](#9-한계와-실패-사례)
10. [역할 분담](#10-역할-분담)
11. [저장소 구조와 문서](#11-저장소-구조와-문서)
12. [브랜치와 통합 상태](#12-브랜치와-통합-상태)
13. [라이선스](#13-라이선스)

---

## 1. 왜 필요한가

| 관점 | 문제 | 이 프로젝트에서 보이는 것 |
| --- | --- | --- |
| 사회적 | 어린이보호구역 주정차는 2021년부터 전면 금지됐지만 불법 주정차는 남아 있고, 키 작은 어린이를 가린다 | 가림 구간 돌발 횡단에서 충돌·정지 여유 |
| 기술적 | 보행자를 본 뒤에야 제동하면 가까이서 나오는 아이 앞에서 정지 거리가 모자란다 | 보이기 전 선제 감속의 효과와 과잉 감속 여부 |
| 산업적 | 저속 셔틀·배송 차량이 다닐 생활도로에는 반복 가능한 시나리오 평가가 필요하다 | 오픈소스 기반의 재현 가능한 시나리오·로그·평가 절차 |

시뮬레이션 기반 교육용 과제이며 실제 도로에서의 안전성을 주장하지 않는다. 현행법상 어린이보호구역은 수동 운전이 원칙이므로, 향후 저속 자율주행 차량이 허용되는 상황을 전제로 그때 필요한 안전 로직을 시뮬레이션에서 확인한다.

## 2. 운행 설계 영역(ODD)

| 항목 | 설정 |
| --- | --- |
| 경로 | CARLA 지도 위 고정 경로 (Town10HD_Opt 편도 2차로, Town01·02 왕복 2차로·이면도로) |
| 속도 | 일반도로 ≤ 50 km/h, 스쿨존 ≤ 30 km/h |
| 교통 참여자 | 어린이 포함 보행자, 주정차 차량(승합차·버스), 정차 통학버스, 차로를 막은 정지 차량 |
| 환경 | 주간 맑음 기본, 밤·비·밤+비(시나리오 S5 날씨 조건) |
| 차로 변경 | **자차 차로를 막은 정지 차량을 피하는 경우에 한해** 같은 방향 왼쪽 차로로 변경 후 복귀 (시나리오 8). 추월·합류 등 일반 차로 변경은 범위 밖 |
| 신호 | 신호 인식은 범위 밖. 한 바퀴 시나리오의 신호 교차로는 녹색으로 고정 |
| 스쿨존 구간 | 정밀 지도·V2I로 받는 구간 정보로 가정(시나리오 yaml의 `zones`). 30 km/h 표지 인식은 교차 확인용 (시나리오 3) |
| 위치 추정 | 범위 밖. 자차 위치는 시뮬레이터 값 사용 |
| 이상 발생 시 | 운전자 개입 없이 최소위험 조작(MRM)으로 차로 안에서 정지(MRC), 재출발은 운영자 리셋 |

**L4 운용 개념:** SAE J3016의 L4처럼 정해진 ODD 안에서 이상이 생겼을 때의 대응(DDT fallback)까지 시스템이 맡는다. 센서 데이터가 끊기면 사람에게 넘기지 않고 스스로 정지한다. 완전한 L4 차량을 만든다는 뜻은 아니다.

**정답 데이터 사용 원칙:** 시뮬레이터가 아는 숨은 보행자의 위치·속도는 평가에만 쓰고 제어에는 쓰지 않는다. 판단 입력은 카메라·LiDAR·자차 상태·지도(구간·횡단보도 위치)뿐이다.

## 3. 시나리오

번호는 결과 발표의 시나리오 번호이며 `scripts/demo.py`의 번호와 같다. 최종 수집기(`run_final_matrix.py`)의 라벨도 함께 적는다.

| 번호 | 상황 | 확인할 동작 | 시나리오 파일 | 지도 | 담당 |
| --- | --- | --- | --- | --- | --- |
| 1 | 주정차 승합차 뒤 아이 돌발 횡단 | 가림 선제 감속, 양보 정지, 횡단 후 재출발 | `s2_parked_crossing.yaml` (수집기 S2 4.5/8/14 m, R1/R2) | Town10 / 01 / 02 | 이용재 |
| 2 | 가림 구간, 보행자 없음 | 과잉 감속 없이 통과(크리프·통과 시간) | `s3_occlusion_only.yaml` (수집기 S3 R1/R2/R3) | Town10 / 01 / 02 | 이용재 |
| 3 | 스쿨존 진입: 30 km/h 표지 + 지도 구간 | 카메라 표지 인식과 지도 구간 둘 다 상한으로, 일치 여부 기록 | `s3_sign_school_entry.yaml` | Town01 | 김재원 |
| 4 | 주행 중 카메라 고장 | Health 고장 → MRM → 차로 안 정지 | `s2_f1_camera_drop.yaml` (수집기 F1) | Town10 | 이용재 |
| 5 | 스쿨존 신호 없는 횡단보도 (27조 7항) | 보행자가 없어도 정지선 앞 정지 2 s 후 출발 | `s5_crosswalk_stop.yaml` | Town10 | 김재원 |
| 6 | 정차한 어린이 통학버스 | 버스 뒤 정지 3 s, 확인 후 10 km/h 이하로 통과 | `s6_school_bus.yaml` | Town10 | 김재원 |
| 7 | 연속 보행자 (재출발 직후 두 번째 출현) | 양보 → 재출발 → 다시 양보 | `s7_consecutive_final_restart.yaml` (수집기 S7) | Town10 | 이용재 |
| 8 | 고장 차량이 자차 차로를 막음 | LiDAR로 정지 장애물 검출 → 왼쪽 차로 변경 → 복귀 (옆 차로가 없으면 정지) | `s8_lane_blocked.yaml` | Town10 | 김재원 |
| lap | Town10 한 바퀴(380 m, 우회전 3회) | 8 → 5 → 5 → 6 을 한 경로에서 연속으로 | `lap_town10.yaml` | Town10 | 김재원 |
| lap_zone6 | 위 한 바퀴를 실제 어린이보호구역처럼 꾸민 판 | 빨간 차로·노면 표시·표지판·펜스 등 직접 만든 소품 24종 | `lap_town10_zone6.yaml` | Town10 | 김재원 |

그 밖에 최종 수집기 조건으로 S5 날씨(밤/비/밤+비, `s5_*.yaml`), S6 옆 차로 큰 차 가림(승합차/버스, `s6_van.yaml`, `s6_bus.yaml`), S1 일반도로 → 스쿨존 진입·이탈(`s1_school_entry_r2.yaml`)이 있다. 수집기 조건 목록은 [`docs/final_handoff_20261209.md`](docs/final_handoff_20261209.md) 3절.

한 바퀴 시나리오는 시나리오 1(아이 횡단)을 넣지 않았다. 횡단 후 재출발이 안 되는 문제(9절)가 남아 있어, 넣으면 그 뒤 항목을 보여 줄 수 없기 때문이다. 시나리오 1은 단독으로 실행한다.

## 4. 시스템 구조

```mermaid
flowchart LR
    carla["CARLA 0.9.15<br/>동기 Δt=0.05 s"] <--> bridge["pp_bridge<br/>센서·자차 상태 발행<br/>제어기·차로 변경 경로"]
    bridge -- image --> yolo["yolo_detector<br/>(C3: CARLA 데이터로 미세조정)"]
    yolo -- detections --> fusion["fusion_tracker<br/>카메라-LiDAR 거리·추적"]
    bridge -- points, ego --> fusion
    fusion -- objects --> rule_det["rule_detector<br/>(rule_v1: 버스·30 표지)"]
    bridge -- image --> rule_det
    fusion -- objects --> risk["rule_risk<br/>= risk_evaluator(가림·양보)<br/>+ 규칙 정지·차로 막힘"]
    rule_det -- rule_detections --> risk
    bridge -- points --> risk
    zone["zone_manager<br/>(구간·LiDAR 가림)"] -- zone_info --> risk
    zone -- speed_request --> sup["supervisor<br/>최소 속도 선택·MRM"]
    risk -- speed_request --> sup
    health["health_monitor"] -- health --> sup
    sup -- target_speed, mode --> bridge
```

- **속도 결정은 한 곳에서:** 모든 판단 노드는 허용 속도를 `speed_requests`로 보내고 `supervisor`가 가장 낮은 값을 골라 제어기로 보낸다. 규칙 정지(횡단보도·통학버스·차로 막힘)도 별도 노드가 아니라 risk의 속도 요청을 낮추는 방식으로 얹었다(`pp_integration/rule_risk.py`). supervisor가 정해진 출처(zone/risk/aeb) 외의 요청을 받지 않게 되어 있어서다.
- **기존 판단 코드는 수정하지 않음:** 이용재의 최종 판단 launch(`presentation_trial.launch.py`, 해시 고정)를 `pp_bringup/launch/demo.launch.py`가 감싸서 risk 노드만 `pp_integration.rule_risk`로 바꿔 띄운다. `rule_stops:=false`면 원래 구성 그대로 돌아 비교 기준이 된다.
- **규칙 탐지기는 퓨전 뒤에:** 버스·표지 탐지기(두 번째 YOLO)가 보행자 탐지기와 같은 순간 GPU를 쓰면 인지→판단 지연 p95가 56 → 66–80 ms로 늘어서, 그 틱의 퓨전이 끝난 뒤 돌게 했다(`pp_integration/rule_detector.py`).
- **락스텝 실행:** 브리지는 매 틱 센서를 발행한 뒤 그 틱의 목표 속도를 받을 때까지 기다린다. 같은 조건이면 계산 속도와 관계없이 같은 주행이 나온다.
- 토픽·메시지·좌표계·단위는 [`docs/interface_agreement.md`](docs/interface_agreement.md)(인터페이스 합의서)를 따른다.

## 5. 핵심 판단 방법

### 가림 구간 선제 감속 (핵심)
가림 끝에서 보행자가 나온다고 가정하고 아래 둘 중 하나를 만족하는 최대 속도로 제한한다. 다가가며 가림 너머가 보이고 아무도 없으면 제한을 푼다.

- 정지 조건: `d − d_margin ≥ v·t_r + v² / (2·a_brake)` (가림 끝까지 거리 d 안에 멈출 수 있음)
- 선통과 조건: `(충돌 지점까지 거리 + 차량 길이 + 여유) / v < w_lat / v_p` (보행자가 통로에 닿기 전에 지나감)

가림 차량은 LiDAR로 차로 가장자리의 정지 물체를 찾아 정한다(`pp_planning` LiDAR 가림 모듈).

### 보행자 양보 (도로교통법 27조)
YOLO 박스 안 LiDAR 점(지면·배경 제거)의 중앙값으로 거리를 구하고 추적으로 속도를 구한 뒤, 진행 통로 진입 시각과 자차 도달 시각을 비교해 감속·정지한다. 횡단을 마친 것이 확인되면 재출발한다.

### 규칙 정지 (시나리오 3·5·6·8, `pp_integration`)
| 규칙 | 입력 | 동작 | 왜 이렇게 했나 |
| --- | --- | --- | --- |
| 횡단보도 일시정지 (5) | 지도의 신호 없는 횡단보도 위치(`scripts/find_crosswalks.py`가 CARLA `get_crosswalks()`와 신호등 정지선으로 찾음) | 1.5 m/s² 이하로 감속해 정지선 0.5 m 앞 정지, 2 s 후 출발 | 판단 노드의 규칙 입력은 bool이고 True면 즉시 0 m/s라서 승차감이 나쁨 → 속도 상한을 거리에 맞춰 낮추는 방식 |
| 통학버스 (6) | 카메라 `bus` 검출 + LiDAR 후보 위치 + LiDAR 옆면 윗모서리 높이 2.9–3.8 m | 버스 뒤 2 m 정지 3 s → 2.78 m/s(10 km/h) 이하로 통과 | 복구 모드의 LiDAR 후보 길이는 항상 6 m라 길이로 버스를 가를 수 없음. 카메라만 쓰면 승합차(sprinter)를 버스로 오검출 → 높이로 거름 |
| 차로 막힘 (8) | LiDAR 자차 통로(±1.2 m) 안의 정지 물체, 차로 폭 방향 1.2 m 이상이면 차량 | 같은 방향 왼쪽 차로가 있으면 30 m에 걸쳐 차로 변경 후 복귀, 없으면 3 m 뒤 정지 | 기존 가림 모듈은 차로 가장자리만, 보행자 검출기는 사람만 봐서 차로 한가운데 정지 차량을 아무도 못 봄(규칙 노드 유무와 관계없이 29 km/h 충돌 재현) |
| 30 km/h 표지 (3) | 카메라 `speed_limit_30` 검출(1280 폭, 10 px 이상 박스) | 지도 구간과 함께 상한, 둘의 일치 여부 로그 | 구간 정보는 지도(V2I)가 1차, 표지는 교차 확인 |

규칙 탐지기 `rule_v1`은 `scripts/collect_rule_dataset.py`로 CARLA에서 직접 모은 데이터(bus / speed_limit_30 / traffic_sign)로 YOLO11n을 학습한 모델이다(mAP50 약 0.72–0.77).

### 센서 감시와 MRM
HealthMonitor가 센서 중단·지연을 감지하면 supervisor가 MRM으로 바꾸고 차로 안에서 정지한다. 재출발은 운영자 리셋으로만 한다.

## 6. 설치

연구실 PC(Ubuntu 22.04, RTX 2080 Ti, NVIDIA 드라이버 595)에서 확인한 구성이다. 세부 기록은 [`docs/setup.md`](docs/setup.md).

```bash
# 1) CARLA 0.9.15 (~8 GB)
mkdir -p ~/carla && cd ~/carla
wget https://carla-releases.s3.us-east-005.backblazeb2.com/Linux/CARLA_0.9.15.tar.gz
tar -xzf CARLA_0.9.15.tar.gz && rm CARLA_0.9.15.tar.gz
sudo apt install -y libomp5 libvulkan1 vulkan-tools python3-pip
pip3 install --user carla==0.9.15 "numpy<2" ultralytics

# 2) ROS 2 Humble (https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)
sudo apt install -y ros-humble-desktop ros-dev-tools ros-humble-rosbag2-storage-mcap

# 3) 저장소 빌드 (pp_planning의 C 확장도 여기서 빌드됨)
git clone https://github.com/yjl78963/programming-project-troy.git ~/programming-project-troy
cd ~/programming-project-troy
source /opt/ros/humble/setup.bash
colcon build --symlink-install && source install/setup.bash

# 4) 모델 가중치 (저장소 models/ 에 포함, SHA256은 models/README.md)
mkdir -p ~/pp_models && cp models/carla_c3_v1.pt models/rule_v1.pt ~/pp_models/

# 5) 스쿨존 소품 패키지 (lap_zone6 등 꾸민 한 바퀴에만 필요)
cd ~/carla && tar -xzf ~/programming-project-troy/assets/schoolzone/package/SchoolZone_slim.tar.gz
```

- `numpy<2` 고정: apt의 cv_bridge 등이 numpy 1.x 기준이다.
- 소품 패키지를 만드는 과정(소스 빌드, 24종 목록, 배치 규칙)은 [`assets/schoolzone/README.md`](assets/schoolzone/README.md).
- CARLA 없이 설치·기능만 확인: `python3 -B scripts/run_final_local_checks.py --output ~/pp_final_runs/local_checks_01`

## 7. 실행

### 시연 (한 줄)

```bash
# 터미널 1: CARLA 서버 (맵 로드까지 약 30–60 s)
cd ~/carla && ./CarlaUE4.sh -quality-level=Epic -prefernvidia

# 터미널 2: 저장소 루트에서
source /opt/ros/humble/setup.bash && source install/setup.bash
python3 scripts/demo.py list          # 시나리오 목록
python3 scripts/demo.py 6             # 통학버스
python3 scripts/demo.py lap_zone6     # 꾸민 Town10 한 바퀴 (약 95 s 주행)
python3 scripts/demo.py 1 --method aeb        # 비교 기준(반응형 AEB)으로 같은 시나리오
python3 scripts/demo.py 8 --no-rules          # 규칙 노드 없이 (비교용)
python3 scripts/demo.py lap_zone6 --rate 0.1  # 검증 때와 같은 느린 락스텝
```

- `demo.py`는 최종 수집기와 같은 launch 인자를 쓰되 bag·GT 카메라 없이 RViz를 켠다. ROS 도메인(97, localhost 전용)도 스스로 설정한다. 시나리오의 지도가 지금 지도와 다르면 CARLA를 다시 띄운다.
- 기본 `--rate`는 1.0(실시간)이다. 8절의 검증 결과는 모두 `realtime_rate 0.1`(느린 락스텝)에서 나왔다(9절).
- 실행 전마다 `scripts/carla_clean.py`(CARLA에 남은 차량·보행자 정리)를 부른다. 단독 실행도 된다: `python3 scripts/carla_clean.py`.

### 결과 수집과 평가 (이용재 최종 수집기)

```bash
export CARLA_ROOT=~/carla
python3 -B scripts/run_final_matrix.py prepare --suite smoke --seeds 1 --output ~/pp_final_runs/smoke_01
python3 -B scripts/run_final_matrix.py run --batch ~/pp_final_runs/smoke_01 --carla-root "$CARLA_ROOT"
python3 -B scripts/run_final_matrix.py review --batch ~/pp_final_runs/smoke_01 --output ~/pp_final_runs/smoke_review_01
```

`--suite comparison`은 같은 16조건 × 제안/AEB/고정 서행, `--suite grid`는 출현 거리 × 보행 속도 × 진입 속도 격자다. 판정 기준과 지표 정의는 [`docs/final_handoff_20261209.md`](docs/final_handoff_20261209.md) 5–6절.

**고정 설정 (8절 결과가 쓴 값).** 수집기(`scripts/run_final_carla_validation.py`)가 launch 인자를 직접 고정하고, 실행 뒤 노드 파라미터 덤프로 다시 확인한다(`verify_parameters`).

| 항목 | 값 |
| --- | --- |
| 프로필 | `--profile latest` (`run_final_matrix`는 항상 latest) |
| 보행자 검출기 | `models/carla_c3_v1.pt`, `conf:=0.7`, `half:=false`(FP32), imgsz 1280 |
| 제어기 | `controller:=own`, `cap_guard_taper:=1.0`(저속 추종 스로틀 테이퍼) |
| 판단 | `occluder_source:=lidar`, `occlusion_creep:=true`, `occlusion_preview`·`occlusion_envelope_tolerance` 켬, `response_grace:=true` |
| 시뮬레이터 | 동기 모드 Δt 0.05 s, 시나리오 yaml의 `seed`, 렌더 품질 Epic |
| 모델 무결성 | SHA256은 `models/README.md` |

**다른 PC에서의 재현.** 연구실 PC(Ubuntu 22.04, RTX 2080 Ti) 외에 두 번째 PC(RTX 5060 Ti, ROS 2 Humble 컨테이너)에서 같은 하네스를 그대로 돌렸다. 검출 평가(C3, conf 0.6)는 두 PC에서 같은 85.7%가 나왔고, creep 실험(8절)은 두 번째 PC에서 수집했다. 컨테이너 안에서 저장소 소유자가 달라 git이 `dubious ownership`으로 멈추면 `git config --global --add safe.directory <작업공간 경로>`를 먼저 실행한다. 지연 수치는 연구실 PC 값만 쓴다.

### 규칙 시나리오 수집 (김재원)

```bash
# 이용재 수집기와 같은 인자·출력, launch만 demo.launch.py로 바꿈. 결과: bag, capture.json, 평가 로그
python3 scripts/run_rule_capture.py --case custom --scenario scenarios/s6_school_bus.yaml \
    --output ~/pp_final_runs/rules/s6 --carla-root ~/carla            # --rule-stops false = 규칙 없이
```

## 8. 결과

연구실 PC(CARLA 0.9.15)에서 실제로 돌린 결과만 적는다(creep 실험만 두 번째 PC). 12/15까지는 `realtime_rate 0.1` 락스텝, 12/16 비교 실험부터는 1배속이다. 모든 수치에 실행 횟수 n을 적었고, 1회짜리는 단일 사례다.

### 비교 실험 48회 (12/16, 커밋 9537953, 1배속, 장면당 1회)

16조건 × 제안/AEB만/고정 서행. 원래 채점은 보행자가 1–39 px만 보이는 순간의 폭 0 정답 상자 때문에 30회를 `INVALID_BOX`로 버렸다. 40 px 미만은 원래 채점 대상이 아니므로 "폭 0이고 40 px 미만인 정답 = 안 보임"으로만 바꿔 다시 채점했다(48/48).

| | 제안 방식 | AEB만 | 고정 서행 |
| --- | --- | --- | --- |
| 충돌 | 1 (S6 승합차) | 5 (S2 14 m, S6 승합차, S6 버스, R1, R2) | 2 (S2 4.5 m, 연속 보행자) |
| 보행자 앞 정지 여유 | 2.5–4.1 m | – | – |
| 완주 | 2/16 | 9/16 | 12/16 |
| bridge 주기 p95 | 89–138 ms | 79–109 ms | 64–108 ms |

- 제안 방식은 보행자 앞에서 모두 멈춰 충돌을 피했지만, 아이가 지나간 뒤 다시 출발하지 못해 미완주했다(9절, 12/16 밤 보완 아래).
- creep(가림 옆 저속 통과, 두 번째 PC, 9537953): 가림 통과 시간 17.4 → 34.1 s(+96%)로 목표(+20% 이하) 미달. 늘어난 시간은 가림 옆 약 15 m 크리프 구간이다. +20% 안에 들려면 그 구간을 약 2.7 m/s 이상으로 지나야 하는데, 가림 끝 2 m에서 나오는 아이 앞에 서려면 약 3.6 m가 필요해 멈출 수 없다(실측: 크리프 1.5–3.0 m/s 9건 중 6건 충돌). 안전을 택했다.
- 저속 추종: `cap_guard_taper`(제어기 스로틀 테이퍼)로 크리프 구간 반복 정지 19회(11/16 S3) → 0회(12/16 creep), 평균 0.40 → 약 0.9 m/s. 장면 조건이 달라 A/B 비교는 아니다. 크리프 진입 때 1회 급감속은 남은 과제.

### 12/16 밤 보완 (커밋 9537953 이후, 위 비교 실험 수치에는 들어 있지 않음)

| 커밋 | 내용 | 확인 (연구실, 1배속, 각 1회) |
| --- | --- | --- |
| a7c69d0 | 스쿨존에서 차로 옆 정차 차량(LiDAR로 차체 + 지붕 확인) 옆은 10 km/h | S6 승합차: s30에서 서행 시작, 아이와 충돌 없음 |
| ea32a3e, f9f0326 | 보이지 않거나 위치를 모르는 사람 때문에 3 s 이상 정지했고 LiDAR 자차 통로(±1.6 m, 15 m)가 비어 있으면 5 → 10 km/h 재출발. 판단 결과가 5틱 연속 없으면 정지 요청을 대신 내 supervisor 입력 누락 잠금 방지 | S2(아이 횡단), S6 버스, 연속 보행자 완주 |
| 53e6d2d | 경로 끝 너머 LiDAR 후보는 통로 막힘으로 보지 않음 | S1: 제안·AEB 완주(이전 세 방식 모두 s 202.6 정지) |
| 38b7488, 046a0ab, 714dbfe | 자차 상태를 평가용 정답 계산 전에 발행, 퓨전 LiDAR 점을 배열로 읽음(결과 비트 단위 동일 확인), 규칙 노드 LiDAR 계산을 발행 경로 밖으로 | 아래 지연 표 |
| ffb190e, f705c53, b88d309, da6bcb8, 642c66c, f5ab1e3 | 재출발 보완: 통로가 3 s 연속 비어야 재출발, 보이는 보행자 양보(PEDESTRIAN_YIELD) 정지도 재출발 대상, 서행 중 정차 차량 앞 끝에서 한 번 멈춰 살핌, 앞에 점이 없는 LiDAR 프레임은 빈 통로, 정차 차량 옆은 통로를 차 반폭+0.3 m로 | S2(da6bcb8): 재출발 후 53.0 m 재정지(승합차 쪽 인도 고정물 4.7 m가 띠에 걸림) → f5ab1e3(띠를 4.5 m까지) 연구실 1배속: **S2 완주 38.1 s, S6 승합차 완주 49.0 s, 둘 다 충돌 0, 30 km/h 초과 0** (12/17 00:24, 각 1회). S6 승합차는 정지 중 퓨전 결과 지연(WAIT_OBJECTS)으로 판단 지연 p95 631 ms |

**처리 지연 (S2 8 m, 제안 방식, 연구실 2080 Ti, 1배속, ms)** — 9537953 열은 FP16 재측정(half_check), f9f0326 열은 FP32. 같은 장면 rules16 FP32 값은 카메라 → 제어 명령 66 / 78, 한 주기 109 / 127로 FP16과 차이 없음.

| 구간 (p50 / p95) | 9537953 | f9f0326 | cd15779 |
| --- | --- | --- | --- |
| 카메라 → 검출 | 25 / 30 | 17 / 23 | 17 / 24 |
| 카메라 → 퓨전 객체 | 57 / 69 | 32 / 42 | 33 / 46 |
| 카메라 → 제어 명령 | 64 / 79 | 45 / 56 | 42 / 56 |
| 한 주기(CARLA 센서 대기 포함) | 108 / 127 | 88 / 99 | 88 / 107 |

검출기 FP16(`half:=true`)은 FP32와 차이가 없었다(카메라→검출 25 / 30 ms). 모델 추론은 약 9 ms이고 나머지는 전처리·전달이다.

### 한 바퀴 (Town10, 380 m, 차로 변경 → 횡단보도 2곳 → 통학버스)

| 실행 | 판 | 완주 | 주행 시간 | 충돌 | 스쿨존 30 km/h 초과 틱 | 감속도 p95 (v>0.3 m/s) | 인지→판단 p95 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| rules8 (12/15) | `lap` (꾸미기 없음) | 2/2 | 95.2 / 98.2 s | 0 | 0 | 1.8 m/s² | 74–78 ms |
| rules11 (12/15) | `lap_school_props` (소품만) | 1/1 | 97.6 s | 0 | 0 | – | – |
| rules12 (12/16) | `lap_zone` / `lap_zone_red` | 2/2 | 95.2 / 94.7 s | 0 | 0 | 1.81 / 1.75 m/s² | 76 / 73 ms |
| rules14 (12/16) | `lap_zone6` / `lap` | 2/2 | 96.6 / 95.2 s | 0 | 0 | 1.82 / 1.81 m/s² | 76.0 / 72.3 ms |

- 꾸미기(빨간 차로·노면 글자·표지판·펜스 등)를 더해도 주행 시간·감속도·지연에 회귀가 없었다(rules14, 같은 코드로 `lap_zone6` 대 `lap` 각 1회).
- 감속도 p95 1.8 m/s²는 편안한 감속 기준(보통 2–3 m/s² 이하) 안이다. 정지 순간 한 틱의 큰 값(10–24 m/s²)은 0.5 m/s → 0 으로 멈추는 마지막 틱 값이라 v > 0.3 m/s 구간만 집계했다.
- 보도 위에 아이를 둔 판(`lap_school`)은 완주하지 못했다(9절).

### 규칙 시나리오 (김재원 담당)

| 번호 | 결과 | n |
| --- | --- | --- |
| 5 횡단보도 | 단독: 정지선 앞 정지, 2 s 후 출발. 스쿨존 시작을 s 10으로 옮겨 진입 초과 해소 | 단독 2회(12/14) + 한 바퀴 완주 7회에 포함(2곳씩) |
| 6 통학버스 | 버스 뒤 정지 3 s, 통과 속도 ≤ 2.69 m/s(10 km/h 이하) | 단독 3회(12/14 rules2·rules5, 12/16 rules13은 이용재 PR #5 결합본) + 한 바퀴 완주 7회에 포함 |
| 8 차로 막힘 | 장애물 48.7 m 앞에서 검출, 왼쪽 차로로 변경 후 복귀, 충돌 0. 규칙 노드 없이는 29 km/h 충돌(재현) | 단독 1회(12/14 rules3) + 한 바퀴 완주 7회에 포함 |
| 3 표지 | 640 폭·20 px 필터일 때 차량 앞 11 m에서야 인식 → 1280 폭·10 px로 바꾼 뒤 꾸민 한 바퀴에서 30 표지 인식 확인(정확한 인식 거리는 미집계) | 1회 + 1회 |

### 이용재 담당 시나리오

최종 수집기 smoke 16조건(12/12, 이용재 12/9 전달본, 각 1회)을 모두 실행했고(16/16 종료 코드 0), 16개 중 15개는 스쿨존 30 km/h 초과 0틱이었다. S1(R2 학교 진입)은 경계 직후 6틱 초과(최대 33.8 km/h)였다. 이후 수정과 재시험은 이용재 Draft PR #4–#8에서 진행했다(12절). 비교 기준(AEB·고정 서행) 대비 결과는 위 비교 실험 48회.

### 인지 (중간 발표 기준, 각 1회)
CARLA 자동 라벨 데이터로 미세조정한 보행자 검출기(C3, 신뢰도 0.6)는 6개 조건(S2, 밤, 비, 밤+비, S6 승합차·버스) 합계 재현율 85.5%를 유지하면서 배경 오검출을 139 → 24개로 줄였다. 비가 주된 저하 요인이었다.

## 9. 한계와 실패 사례

숨기지 않고 원인까지 확인한 것을 적는다.

| 항목 | 현상 | 확인한 원인 | 상태 |
| --- | --- | --- | --- |
| 시나리오 1 재출발 | 아이 앞 양보 정지는 되지만 횡단 후 다시 출발하지 않음(비교 실험 제안 방식 미완주의 원인) | 정지 상태에서 아이 박스가 화면 끝에 잘림(TRUNCATED_BOX) → 퓨전이 위치를 확정하지 못해 보류 → 판단이 "건넜다"는 근거를 얻지 못함. 안전 쪽 실패(멈춰 있음) | 판단 쪽 정책은 이용재 PR #4–#8에서 미해결. 12/16 밤 김재원 규칙 노드에서 LiDAR 통로 확인 재출발로 보완(8절) |
| 보도 위 아이 | 한 바퀴에 보도를 걷는 아이를 두면 s 184 부근에서 영구 정지 | 퓨전 위치 미확정(LIDAR_DEPTH_DISAGREEMENT/INSUFFICIENT_POINTS) → risk 응답 없음 → supervisor 입력 누락 잠금 | 한 바퀴 시연은 아이 없는 판 사용 |
| 버스 s 290 위치 | 버스를 첫 위치(s 290)에 두면 2/2 모두 s 276에서 영구 정지 | 버스 근처 사람 검출의 깊이 분산이 커서(DEPTH_SPREAD_TOO_LARGE) 퓨전 보류가 반복 → 위와 같은 잠금 | 버스를 s 362로 옮김(감춘 것이 아니라 원인 확인 후 이동). 근본 수정은 이용재 PR |
| 판단 지연 | 카메라→제어 명령 p95 79 ms (목표 50 ms) | 구간 분해: 검출기가 자차 상태를 기다림(브리지 발행 순서), 퓨전의 점별 파이썬 변환 | 12/16 밤 수정으로 p50 45 / p95 56 ms. p95는 아직 목표 초과 |
| 실행 배속 | 검증은 모두 `realtime_rate 0.1` | ROS 준비 시간을 확보하는 최종 수집기 기본값 | 1배속 기록은 시연 리허설로 따로 확인 필요 |
| 가림 통과 시간 | creep +96% (목표 +20% 이하) | 가림 끝 2 m 출현 아이 앞 정지 거리 때문에 크리프 속도를 올릴 수 없음 | 안전 우선으로 미달 수용 |
| 첫 횡단보도 정지 시간 | 설정 2 s인데 한 바퀴 첫 횡단보도에서 약 7 s 정지 (rules8) | 미확인 | 기록만 |
| S1 진입 초과 | 12/12 smoke S1에서 스쿨존 경계 직후 6틱 30 km/h 초과(최대 33.8 km/h, 1회) | 경계 전 감속 여유 부족 | 이용재 PR #4에서 보완(이 main 반영 범위 밖) |
| 표지 인식 거리 | 1280 폭으로 바꾼 뒤 인식 거리 미집계 | – | 로그(`grep "sign confirmed"`)로 집계 가능 |
| 신호 | 신호등을 읽지 않음 | ODD 밖 | 한 바퀴 신호는 녹색 고정 |

## 10. 역할 분담

| | 김재원 (팀장) | 이용재 |
| --- | --- | --- |
| 시뮬레이션·환경 | CARLA 환경·브리지(`pp_bridge`), 센서 구성, 시나리오 작성, 가시성 정답·자동 라벨링, 연구실 PC 실주행 전부 | – |
| 인지 | 보행자 검출기 C3 학습(CARLA 자동 라벨), 규칙 탐지기 rule_v1(버스·30 표지) 데이터 수집·학습 | 카메라-LiDAR 거리 추정·추적(`pp_tracking`), LiDAR 가림 인식 |
| 판단 | 규칙 정지(횡단보도·통학버스·표지), 차로 막힘 검출·차로 변경(`pp_integration`) | 구간·가림 선제 감속, 보행자 양보(`pp_planning` zone/risk), supervisor·MRM, HealthMonitor, AEB 기준(`pp_safety`) |
| 제어 | Stanley 조향 + 저크 제한 속도 프로파일 + PID 직접 구현(`pp_bridge/controller.py`) | – |
| 시나리오 | 3·5·6·8, 한 바퀴, 스쿨존 소품 24종 | 1·2·4·7, S5 날씨·S6 가림 조건 |
| 평가 | 규칙 시나리오 수집기(`run_rule_capture.py`), 시연 실행기(`demo.py`) | 최종 수집·평가 도구(`run_final_matrix.py`, `pp_eval`), 재생 검사 |

이용재는 CARLA를 자기 PC에서 돌릴 수 없어, 모든 실주행은 김재원 연구실 PC에서 했고 결과를 공유 폴더로 넘겨 함께 분석했다.

## 11. 저장소 구조와 문서

```text
.
├── README.md
├── LICENSE                 # AGPL-3.0
├── models/                 # carla_c3_v1.pt(보행자), rule_v1.pt(버스·표지) + SHA256
├── assets/schoolzone/      # 스쿨존 소품 24종: 생성 스크립트, FBX 원본, CARLA 설치 패키지
├── scenarios/              # 시나리오 yaml (3절 표)
├── scripts/                # demo.py, 수집기, 평가, find_crosswalks/find_signs/find_lap 등
├── src/
│   ├── pp_msgs/            # 메시지 정의
│   ├── pp_bridge/          # CARLA 브리지, 제어기, 날씨·교통, 고장 주입, 가시성 정답, 꾸미기(dressing.py)
│   ├── pp_detection/       # YOLO 검출
│   ├── pp_tracking/        # 거리 추정·추적
│   ├── pp_planning/        # zone_manager, risk_evaluator, supervisor, LiDAR 가림
│   ├── pp_safety/          # health_monitor, aeb_baseline
│   ├── pp_integration/     # 규칙 정지(rule_risk), 규칙 탐지기, 차로 막힘 검출
│   ├── pp_eval/            # 지표 계산·그래프
│   └── pp_bringup/         # launch, 파라미터 (demo.launch.py, presentation_trial.launch.py)
├── results/                # 결과 요약 (소용량)
└── docs/                   # 합의서, 설계·검증 기록
```

주요 문서

- [인터페이스 합의서](docs/interface_agreement.md): 토픽·메시지·좌표계·판단 규칙
- [최종 통합 전달(이용재, 12/9)](docs/final_handoff_20261209.md): 수집기 조건·지표 정의·판정 기준
- [스쿨존 소품](assets/schoolzone/README.md): 만드는 과정, 빌드 문제와 해결
- [모델 기록](docs/models/carla_c3_v1.md), [환경 구축](docs/setup.md)
- 11월 계획 단계 README: [docs/archive/README_2026-11-10.md](docs/archive/README_2026-11-10.md)

rosbag 등 대용량 원본은 저장소에 넣지 않고 팀 공유 폴더에 둔다.

## 12. 브랜치와 통합 상태

| 브랜치 | 내용 | main 반영 |
| --- | --- | --- |
| `feat/yongjae-final-validation-20261130` | 이용재 12/9 최종 전달본 (85cb880) | 이번 반영에 포함 |
| `feat/jaewon-final-scenarios` | 김재원 시나리오 3·5·6·8, 한 바퀴, 꾸미기 (85cb880 위) | 이번 반영에 포함 |
| `feat/jaewon-schoolzone-assets` | 스쿨존 소품 24종 | 이번 반영에 포함 |
| `feat/yongjae-lab-smoke-20261214` (PR #4) → `feat/yongjae-response-yield-20261215` (PR #5) → `feat/yongjae-rules13-evidence-20261216` (PR #6) | 이용재 연구실 smoke 후속 수정, 퓨전 보류 시 잠금 방지·양보 해제 보완 | 연구실 재시험 결과를 보고 결정 |
| `test/jaewon-pr5-combined` | 위 PR과 김재원 브랜치를 합친 시험용 | 시험용, 반영하지 않음 |

## 13. 라이선스

이 저장소는 [GNU AGPL-3.0](LICENSE)으로 배포한다. 보행자·규칙 탐지에 쓰는 Ultralytics YOLO가 AGPL-3.0이고, 그 위에서 학습한 가중치(`models/`)를 함께 배포하기 때문이다.

| 구성 요소 | 라이선스 |
| --- | --- |
| CARLA 0.9.15 | MIT (에셋 CC-BY) |
| ROS 2 Humble | Apache-2.0 |
| Ultralytics YOLO11 | AGPL-3.0 |
| OpenCV / Open3D | Apache-2.0 / MIT |
| 스쿨존 소품의 한글 글꼴 Noto Sans CJK | SIL OFL 1.1 |

스쿨존 소품의 형상·텍스처는 스크립트로 직접 만들었고 외부 3D 모델은 쓰지 않았다.

## 참고 자료

- [CARLA 0.9.15 문서](https://carla.readthedocs.io/en/0.9.15/)
- [Autoware Occlusion Spot 모듈 (설계 참고)](https://autowarefoundation.github.io/autoware_universe/latest/planning/behavior_velocity_planner/autoware_behavior_velocity_occlusion_spot_module/)
- [Ultralytics YOLO](https://github.com/ultralytics/ultralytics)
- [SAE J3016 자동화 수준](https://www.sae.org/standards/content/j3016_202104/)
- 도로교통법 제27조(보행자의 보호)
