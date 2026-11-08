# 통합 예행연습: 녹화본 재생 (CARLA 없이)

녹화본을 실시간으로 재생해 검출부터 Supervisor까지 전체 파이프라인을 돌려 보는 절차. CARLA나 연구실 PC 없이 확인할 수 있다. **노드를 바꾸면 PR 전에 이 절차로 1배속 한 번 돌리고 `integ_watch` 요약을 PR에 붙인다.**

- 개루프: 녹화본의 자차는 녹화 당시대로 움직이므로 판단 결과가 자차를 움직이지 않는다. 확인할 수 있는 것은 토픽 연결, 틱 맞춤, 노드가 틱마다 답하는지, 처리 시간, 판단 값이 그럴듯한지까지다
- 폐루프(판단 → 제어 → CARLA)는 `integ.launch.py mode:=carla`(연구실)

## 1. 작업 폴더 만들기 (한 번)

두 브랜치를 합친 로컬 전용 폴더. push하지 않는다.

```bash
# 1) 저장소에서 두 브랜치 받기
cd ~/programming-project-troy && git fetch origin

# 2) 임시 폴더에 합치기
git worktree add -b integ/local ~/pp_integ origin/feat/jaewon-control
cd ~/pp_integ && git merge --no-edit origin/feat/yongjae-prototype-checkpoint

# 3) 빌드
colcon build --symlink-install
```

브랜치가 바뀌면 다시 합친다(파이썬·launch만 바뀌면 `--symlink-install`이라 다시 빌드할 필요 없음, 새 패키지·실행 파일이 생기면 빌드).

```bash
cd ~/pp_integ && git fetch origin
git merge --no-edit origin/feat/jaewon-control origin/feat/yongjae-prototype-checkpoint
colcon build --symlink-install
```

## 2. 실행

녹화본: 공유 폴더 `pp_share/pp_bags/20261103_S2_samples/`(S2 d25m·d8m·d8m_F1). 터미널 두 개를 쓴다. **A(기록기)를 먼저** 켠다.

```bash
# 터미널 A: 틱별 기록. 녹화본이 끝나고 5 s 뒤 요약을 출력하고 종료
source ~/pp_integ/install/setup.bash && mkdir -p ~/pp_runs/integ
ros2 run pp_integration integ_watch --ros-args \
  -p use_sim_time:=true -p csv:=$HOME/pp_runs/integ/s2_d25m.csv
```

```bash
# 터미널 B: 파이프라인 + 녹화본 재생 (YOLO 로딩을 위해 8 s 뒤 재생 시작)
source ~/pp_integ/install/setup.bash && cd ~/pp_integ
ros2 launch pp_bringup integ.launch.py mode:=bag rate:=1.0 \
  bag:=$HOME/pp_bags/20261103_S2_samples/20261103_S2_d25m_vp2_seed1
```

주요 인자:

| 인자 | 기본 | 설명 |
| --- | --- | --- |
| `rate` | 1.0 | 재생 속도. 처리량 문제인지 가를 때 0.25 |
| `method` | proposed | `aeb`(Baseline A), `fixed_slow`(Baseline B) |
| `half` | true | GTX 10 시리즈는 `false`(FP16이 느림) |
| `lane_width` / `left_lanes` | 3.5 / 1 | 차도 가장자리 계산. R1·R2는 `lane_width:=4.0` |
| `dds_profile` | auto | `scripts/fastdds_local.xml`(공유 메모리 8 MB). 없으면 best-effort 구독자가 카메라 프레임(2.7 MB)을 대부분 잃음. 두 PC 연결 시 `none` |
| `bag_delay` | 8.0 | 노드 시작 후 재생까지 대기(s) |
| `feet_margin_px` | 2.0 | 발 조건(아래 4절). −1 = 전부 보임 |

## 3. 결과 읽기

`integ_watch` 요약 예(정상이면 단계마다 거의 모든 틱에 답이 있어야 함):

```
=== integ_watch: 294 ticks (tick 19993..20286) ===
  detections       294 / 294
  fusion status    294 / 294
  risk status      294 / 294
  objects          277 / 294      ← fusion이 객체 목록을 낸 틱
  risk request     243 / 294      ← risk가 속도 요청을 낸 틱
  target_speed     294 / 294
  [fusion] ...                    ← 틱별 결과 이유 분포
  [risk status] ...
  [mode reason] ...
  ego -> target latency: median ...
```

- `SUPERSEDED:<이유>`: 계산을 마치기 전에 다음 `/ego/state`가 와서 그 틱을 버림(`NONE` = 계산 기회 자체가 없었음 → 처리량 문제)
- `NO_REQUEST:<이유>`: 틱은 처리했지만 요청을 안 냄(입력 오류·기한 초과 등)
- risk·fusion 틱별 결과는 `pp_integration`이 낸다(`/perception/fusion_status`의 `SUPERSEDED`, `/planning/risk_status`). 이용재 노드 코드는 그대로
- 처음 본 객체가 발행되기까지(속도가 채워지기까지) 틱 수: `python3 scripts/velocity_delay.py <CSV>...`(보행자별 첫 검출 → 첫 발행, 그 사이 보류 이유, 틱마다 추적 상태 `fusion_tracks`로 위치 실패 / 새 트랙·속도 거부 구분)
- CSV 열: 틱, 경로 거리·속도, GT 아이 거리·보이는 픽셀, 검출 수·최고 점수, fusion 결과, 객체 수·거리, health, zone·risk·aeb 요청과 이유, 목표 속도·emergency, 모드·이유, 자차 상태 → 목표 속도 지연, 보행자별 GT(`gt_walkers`), fusion 추적 상태(`fusion_tracks`)

노드별 CPU(처리량 문제를 볼 때): 터미널 C를 B보다 먼저 실행

```bash
# fusion이 뜰 때까지 대기 → YOLO 로딩 8 s → 15 s 측정
while ! pgrep -f fusion_tracker_ctx >/dev/null; do sleep 0.5; done
sleep 8 && top -b -d 1 -n 15 -c -w 400 > ~/pp_runs/integ/top_raw.txt

# 노드별 평균 CPU(%) (100% = 코어 1개)
for n in yolo_detector fusion_tracker_ctx health_monitor zone_manager \
         risk_evaluator_ctx supervisor "bag play"; do
  grep -F "$n" ~/pp_runs/integ/top_raw.txt | grep -v grep \
    | awk -v n="$n" '{s+=$9; c++} END {if (c) printf "%-22s %6.1f %%\n", n, s/c}'
done
```

## 4. 제공자(이용재 노드에 넣는 문맥)

`src/pp_integration/pp_integration/context.py`. 11/07 PR #3 코멘트에서 정한 11/11 기준 가정:

- 지면: 평지, `base_link` z = 0(브리지가 `base_link`를 지면에 두고 카메라는 1.6 m 위)
- 발(11/08): 박스 아랫변이 화면 아래 끝 2 px 안이면 발 안 보임(fusion은 그 박스 위치를 확인 안 함), 아니면 보이고 지면 위. `feet_margin_px:=-1`이면 11/07처럼 전부 보임. 물체에 하반신이 가려지면 거리가 멀게 나옴(한계)
- 차도 가장자리: 경로(차로 중심)에서 오른쪽 `lane_width/2`, 왼쪽 `lane_width/2 + left_lanes·lane_width`. 보행자 거리 ≥ 0, 차로 쪽 속도는 차로 중심으로 향하면 +
- 횡단보도 일시정지 규칙(27조 7항): S2에는 없음 → False
- 형상: `zone_manager.yaml`의 가림 뒤 여유·자차 반폭·가림 출처를 risk도 같이 씀

## 5. 11/07 첫 예행연습 결과

PR #3 코멘트(11/08), 결과 파일은 공유 폴더 `pp_share/pp_runs/integ/`(집 PC `~/pp_runs/integ/`와 같은 구조, 예행연습 결과는 계속 여기에 둠). 요약: 연결 동작, 0.25배속에서 판단까지 데이터가 흐름. 문제 6개(시작 첫 틱 MRM latch, fusion 틱 전체 보류, 소실 보행자 양보 해제 없음, best-effort 큰 이미지 손실, 1배속 fusion 과부하, 경로 양 끝 `route_s` 정의 차이 → 브리지 쪽 수정함)

## 6. CARLA 폐루프 (연구실 PC, 11/08~)

PR #3의 시험 모듈(이용재, 11/08 `1da8187`)을 `p0_trial:=true`로 고른다. 기본 노드·`integ.launch` 기본값은 그대로.

- supervisor: `pp_planning.supervisor_startup_trial` — 정지한 첫 틱부터 목표 0(emergency 아님)으로 기다리고, 같은 틱의 risk·health가 **다음 틱 전에** 3틱 연속 오면 운용 시작. 첫 틱부터 실제 시간 5 s가 지나면 `STARTUP_TIMEOUT`(latch)
- risk: `pp_planning.risk_context_trial` — 우리 `risk_ctx`(790f8fe 고정 사본) + 속도 −0.05~0 m/s를 0으로
- 둘 다 콘솔 명령이 없어서 `python3 -m`으로 실행 → `colcon build --symlink-install` 필요

락스텝에서는 시작 단계 동안 supervisor가 바로 목표 0을 내서 브리지가 곧바로 다음 틱으로 간다. fusion이 그보다 늦으면 준비 횟수가 계속 0으로 돌아가 5 s 뒤 timeout → `realtime:=true realtime_rate:=0.25`(실제 시간 5 ticks/s)로 틈을 준다. 운용 시작 뒤에는 브리지가 supervisor 답을 기다리므로 속도는 노드 처리 속도에 맞춰진다. 브리지 첫 틱 전 대기 `start_delay`(통합 기본 10 s)는 YOLO 로딩 시간.

```bash
# 터미널 A: 틱별 기록
ros2 run pp_integration integ_watch --ros-args -p use_sim_time:=true \
  -p csv:=$HOME/pp_runs/integ/closed_s2_p0.csv

# 터미널 B: 폐루프 (저장소 폴더에서)
ros2 launch pp_bringup integ.launch.py mode:=carla p0_trial:=true \
  realtime:=true realtime_rate:=0.25 gt:=true \
  scenario:=$PWD/scenarios/s2_parked_crossing.yaml
```

예상(2·3번 기본안이 들어오기 전): 출발 → 가림 구간 감속(`OCCLUSION_STOP_BOUND`) → 아이 첫 관측 틱에 fusion이 틱 전체를 보류(속도 확정에 최소 1틱) → risk 요청 없음 → supervisor 0.8 s 뒤 입력 누락 latch(최대 제동). 서기는 하지만 이유가 `PEDESTRIAN_YIELD`가 아니고 재출발 없음(`/system/reset`까지 정지).
