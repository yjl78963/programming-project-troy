# 환경 구축 기록 (연구실 PC)

검증한 명령만 적는다. 2026-11-02 김재원.

## 사양
- Ubuntu 22.04, RTX 2080 Ti (11 GB), NVIDIA 드라이버 595 (open)
- CARLA 0.9.15 (바이너리, Docker 미사용), ROS 2 Humble, Python 3.10

## 설치
```bash
# GPU 드라이버
sudo apt install -y nvidia-driver-595-open && sudo reboot

# CARLA 0.9.15 (~8 GB)
mkdir -p ~/carla && cd ~/carla
wget https://carla-releases.s3.us-east-005.backblazeb2.com/Linux/CARLA_0.9.15.tar.gz
tar -xzf CARLA_0.9.15.tar.gz && rm CARLA_0.9.15.tar.gz
sudo apt install -y libomp5 libvulkan1 vulkan-tools python3-pip
pip3 install --user carla==0.9.15 "numpy<2"

# ROS 2 Humble: https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html
sudo apt install -y ros-humble-desktop ros-dev-tools ros-humble-rosbag2-storage-mcap
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
```
- LocalPlanner는 `~/carla/PythonAPI/carla/agents`를 쓴다 (bridge 파라미터 `carla_pythonapi`).
- `numpy<2` 고정: apt의 cv_bridge 등이 numpy 1.x 기준.

## 빌드·실행
```bash
cd ~/programming-project-troy
colcon build --symlink-install
source install/setup.bash

# 터미널 1
cd ~/carla && ./CarlaUE4.sh -quality-level=Low -prefernvidia
# 터미널 2 (저장소 루트에서)
ros2 launch pp_bringup s2.launch.py
```

## 측정 기준선 (2026-11-02, Town10HD_Opt)
| 조건 | ticks/s | 비고 |
| --- | --- | --- |
| 센서 없음, Low | 229.8 | `scripts/sync_tick_test.py --no-sensors` |
| 카메라+LiDAR, Low | 59.2 | 센서 누락 0 |
| 브리지 v0, realtime | 20.0 | rosbag 67 s, 토픽별 메시지 수 일치 |
| Epic, VRAM | — | CARLA 약 6.1 GB / 11 GB |

## 주의
- rclpy에서 `uint8[]` 필드에 `bytes`를 넣으면 매우 느리다 → `array.array('B')`로 넣는다 (2.9 → 20 ticks/s).
- 동기 모드 클라이언트가 비정상 종료되면 서버가 멈춘 것처럼 보인다 → `pkill -f CarlaUE4` 후 재시작.
- 오토파일럿 차량은 끄고(set_autopilot False) 한 틱 진행한 뒤 destroy 해야 종료 시 abort가 안 난다.
- 날씨는 CARLA 서버에 남는다. 브리지가 종료 시 원래 날씨·가로등으로 되돌리지만, 브리지가 강제 종료(kill -9 등)되면 남을 수 있다 → S2를 돌리기 전 로그의 `weather: unchanged (server current: ...)` 줄에서 sun_altitude_angle이 양수인지 확인한다.

## 시나리오 파일 (scenarios/)
| 파일 | ID | 바뀌는 것 (S2 대비) |
| --- | --- | --- |
| `s2_parked_crossing.yaml` | S2 | 기준 (자차 바깥 차로, 갓길에 Sprinter, 트리거 8 m) |
| `s5_night_clear.yaml` | S5 night | 날씨 `ClearNight` (가로등·전조등 자동 ON) |
| `s5_day_rain.yaml` | S5 rain | 날씨 `HardRainNoon` |
| `s5_night_rain.yaml` | S5 night_rain | 날씨 `HardRainNight` |
| `s6_van.yaml` | S6 van | 자차 안쪽 차로(`route.lane_shift: 1`), 바깥 차로에 Sprinter 정차(`placement: right_lane`, 앞끝 58 m), 트리거 12 m, 횡단 9 m. S6 bus의 기준 조건 |
| `s6_bus.yaml` | S6 bus | 위와 같고 가림 차량만 `vehicle.mitsubishi.fusorosa`(10.3×3.9×4.3 m, 미러 포함), 트리거 16 m, 횡단 9.5 m |

```bash
# S5는 Epic으로 (Low는 야간 조명·비 표현을 대부분 생략)
cd ~/carla && ./CarlaUE4.sh -quality-level=Epic -prefernvidia
ros2 launch pp_bringup s2.launch.py scenario:=$PWD/scenarios/s5_night_rain.yaml detection:=true gt:=true
python3 scripts/record_bag.py --scenario scenarios/s5_night_rain.yaml   # -> YYYYMMDD_S5_night_rain_d8m_vp2_seed1
```
- `variant`가 녹화본 이름에 들어간다. 적용된 날씨는 `/sim/events`의 `weather` 이벤트에 남는다.
- S6 첫 실행 때 브리지 로그에서 확인: `route ... lane -1`, `occluder ... LxWxH`, `occluder settled: drift/roll/pitch`(경고가 뜨면 `physics: false`), 보행자 스폰 성공.
- S6 배치 이유: 갓길에 세우면 버스(bbox 폭 3.94 m, 미러 포함)가 연석에 걸려 6° 기울고, 차선 쪽으로 당기면 미러가 자차 경로에 닿는다 → 자차를 안쪽 차로로 옮기고 가림 차량은 바깥 차로 가운데에 세운다.
- S6 트리거: 아이가 한 차로를 더 건너므로, 자차 앞이 횡단선에 닿은 뒤 아이가 자차 옆면에 닿기까지의 시간이 S2 d8m(약 0.35 s)과 비슷하도록 정했다 (11/03 실측: 버스 0.43 s).
- 박스 트럭(`vehicle.carlamotors.carlacola`, 5.2×2.6×2.5 m)은 Sprinter와 크기가 거의 같아 S6 조건에서 뺐다.
- `front_s`는 가림 차량 앞끝 위치. S2 로그의 `front s=` 값과 맞추면 횡단선이 S2와 같아진다.
- `s2.launch.py`는 브리지가 끝나면 launch 전체를 종료한다(`exit_with_bridge:=true` 기본값). 그래서 여러 실행을 `;`로 이어 붙이거나 스크립트로 반복할 수 있다. 판단 노드 등을 계속 띄워 두려면 `exit_with_bridge:=false`.

## 자동 라벨링 (scripts/export_yolo_labels.py)
녹화본(mcap, `gt:=true`로 녹화) → YOLO 데이터셋. 같은 틱의 카메라 이미지와 정답 박스(보이는 부분)를 짝짓는다.
```bash
python3 scripts/export_yolo_labels.py ~/pp_bags/20261103_epic --out ~/pp_datasets/test --preview 10
# 분할은 녹화본 단위: --val <이름 일부>  예) --val S5_night_rain     클래스 고르기: --classes person car
```
- 정답 출처는 녹화본마다 자동 선택:
  - `/sim/gt/segments`가 있으면(11/03 투영 매칭 이후 녹화): 보이는 모든 물체, 클래스 person·bicycle·car·motorcycle·bus·truck. 맵에 원래 세워진 주차 차량도 포함. `--min-px` 40·`--min-h` 10 px 미만 물체는 회색(114)으로 칠한다(라벨 없는 물체를 배경으로 배우지 않게).
  - 없으면(예전 녹화본): 사람만. 작은 보행자 프레임과 보행자 2명 이상 프레임은 버린다.
- 사람 없는 프레임은 `--neg-every`(기본 5)개 중 1개. 사람 프레임이 적은 녹화본은 20 정도로.
- 결과: `images/{train,val}`, `labels/{train,val}`, `data.yaml`, `export_meta.yaml`(녹화본별 개수·클래스별 박스 수·설정·커밋), `preview/`(클래스별 색 박스).

## GT 투영 매칭 (bridge, `gt:=true`)
- CARLA 0.9.15 인스턴스 분할 ID ≠ 액터 ID → 각 액터의 3D 박스를 카메라에 투영해, 분할 조각의 픽셀이 가장 많이 들어가는 같은 종류(보행자/차량) 액터와 1:1로 짝짓는다(`pp_bridge/gt_vis.py`).
- `/sim/gt/actors`의 `visible_pixels`·`visible_bbox`가 보행자 여러 명·차량에도 채워진다. 새 토픽 `/sim/gt/segments`(`VisibleSegmentArray`): 보이는 조각 전부(태그, 픽셀 수, 박스, 짝지은 액터 ID, 없으면 0).
- 로그: 처음 보행자 1명이 보일 때 예전 규칙과 같은지 한 번 확인(`agrees with` / `DIFFERS from`), 100틱마다 틱당 조각 수·매칭 수.

## 일괄 녹화 (scripts/record_batch.sh)
CARLA를 켜 둔 상태(S5는 Epic)에서 여러 시나리오를 녹화 + YOLO + GT + 검출 프로브로 연달아 돌린다.
```bash
scripts/record_batch.sh                      # S2, S5 3종, S6 van·bus -> ~/pp_bags/<오늘>_epic
OUT=~/pp_bags/test scripts/record_batch.sh scenarios/s6_bus.yaml
```
- 트리거 거리에 `TRIGGER_ADD`(기본 17 m)를 더한다: 아이가 오래 보여야 검출을 잴 수 있음 (S2 8 → 25 m = 예전 d25m). `TRIGGER_ADD=0`이면 YAML 값 그대로.
- 실행별 로그 `<OUT>/logs/`, 끝에 녹화본별 재현율·첫 검출·배경 오검출 표.

## 데이터 수집 장면 (scenarios/c1_collect_*.yaml, pp_bridge/traffic.py)
YAML `traffic:` 블록 → 자차 경로 주변에 차량(Traffic Manager 오토파일럿)과 보행자(AI, 어린이 30 %, 일부 무단횡단)를 뿌리고, 자차도 Traffic Manager로 경로를 따라 달린다(앞차·신호에 선다). `max_ticks`로 끝난다. 평가 거리(스폰 10번)와 다른 경로를 쓴다.
```bash
DETECT=false OUT=~/pp_bags/$(date +%Y%m%d)_collect scripts/record_batch.sh scenarios/c1_collect_*.yaml
python3 scripts/export_yolo_labels.py ~/pp_bags/<날짜>_collect --out ~/pp_datasets/c1 --every 5 --neg-every 20 --preview 20
```

## 검출기 비교 (scripts/eval_detector.py)
같은 녹화본 이미지로 여러 모델을 탐지 노드와 같은 설정·필터로 돌리고, 프로브와 같은 기준(숨은 보행자 가시 픽셀 ≥ 40, 30 m 이내)으로 재현율·첫 검출 거리·배경 오검출을 비교한다. 기존 모델은 실시간 프로브 수치와 같아야 한다(스크립트 검증).
```bash
python3 scripts/eval_detector.py ~/pp_bags/20261103_epic --models ~/pp_models/yolo11n.pt ~/pp_runs/c1_test/weights/best.pt
```
