# 재인증 후 실제 자료 분석·수정 체크포인트

작업본 `/home/jaey/programming-project-troy-smoke-20261214`, 브랜치 `feat/yongjae-lab-smoke-20261214`. 기존 final/closeout와 원본 로그·bag을 보존했다. 이 문서가 `lab_smoke_followup_20261214.md`의 자료 미접근 상태를 갱신한다. 실제 새 CARLA 실행은 **0회**다.

## 김재원: GitHub에서 새 폴더에 설치

검토·다운로드용 [Draft PR #4](https://github.com/yjl78963/programming-project-troy/pull/4). 수정 후 CARLA 재실험과 아래 현장 기준 확인 전까지 Draft를 유지한다.

이 절부터 실행한다. 기준 checkpoint는 `0f09bfa`이고, 게시용 후속 커밋은 설치 안내·진행 기록만 갱신한다. PR base는 `feat/yongjae-final-validation-20261130`(`85cb880`)이며 기존 PR #3과 별개다. 아래 clone은 기존 연구실 작업본에 적용하는 overlay가 아니다. 지정 폴더가 이미 있으면 새 이름을 사용한다.

```bash
git clone --single-branch --branch feat/yongjae-lab-smoke-20261214 \
  https://github.com/yjl78963/programming-project-troy.git \
  "$HOME/troy-smoke-github-20261214"
cd "$HOME/troy-smoke-github-20261214"
git checkout feat/yongjae-lab-smoke-20261214
git status --short --branch
git rev-parse HEAD
```

이후 모든 명령은 이 새 폴더에서 실행한다. 저장소에 필요한 통합 provider가 이미 포함돼 있으므로 과거 patch/overlay나 `materialize_replay_context.py`를 추가 적용하지 않는다. GitHub ZIP을 쓰면 수집기의 Git HEAD 기록이 불가능하므로 위 Git clone을 사용한다. 기록된 검사 파일은 이전 실행의 증거이며, 새 설치의 검사는 아래 새 출력으로 실행한다.

연구실의 기존 Ubuntu 22.04/ROS2 Humble/CARLA0.9.15·Python3.10 환경을 사용한다. `/usr/bin/python3`에서 기존 torch CUDA·ultralytics·numpy·PyYAML·ROS 메시지와 rosbag2 MCAP plugin을 사용할 수 있어야 한다. `colcon`, C 컴파일러, `python3-dev`는 네이티브 투영 빌드에 필요하다. 새 모델이나 TensorRT engine으로 바꾸지 않는다.

모델은 저장소에 포함하지 않는다. 연구실에서 사용한 기존 `$HOME/pp_models/carla_c3_v1.pt`를 재사용한다. 없으면 검증된 C3 원본을 이 경로에 별도로 복사하고 다음 검사를 통과시킨다. 첫 실행 시 임의의 stock YOLO 모델을 내려받아 대체하지 않는다. 실제 launch와 capture 모두 이 C3 경로를 사용하며 수집기도 같은 SHA256을 확인한다.

```bash
source /opt/ros/humble/setup.bash
export PYTHONDONTWRITEBYTECODE=1
/usr/bin/python3 -B - <<'PY'
import hashlib, json
from pathlib import Path
import torch
from ultralytics import YOLO
runtime = json.loads(Path('src/pp_bringup/config/final_validation_runtime.json').read_text())
model = Path.home() / 'pp_models' / runtime['model_name']
if not model.is_file():
    raise SystemExit('검증된 C3 모델을 먼저 준비: ' + str(model))
actual = hashlib.sha256(model.read_bytes()).hexdigest()
if actual != runtime['model_sha256']:
    raise SystemExit('C3 MODEL SHA256 MISMATCH: ' + actual)
if not torch.cuda.is_available():
    raise SystemExit('CUDA 사용 불가: 기존 연구실 Python/torch 환경 확인 필요')
print('MODEL_SHA256_OK', actual)
print('torch', torch.__version__, 'CUDA', torch.version.cuda)
PY
colcon build --symlink-install --base-paths src --event-handlers console_cohesion+
source install/setup.bash
/usr/bin/python3 -B - <<'PY'
from pp_planning.lidar_occluder_core import PROJECTION_BACKEND
print('PROJECTION_BACKEND', PROJECTION_BACKEND)
assert PROJECTION_BACKEND == 'native_verified', '이 폴더에서 네이티브 투영 빌드를 확인할 것'
PY
/usr/bin/python3 -B scripts/run_final_local_checks.py \
  --output "$HOME/pp_runs/integ/local_smoke_github_20261214_01"
```

로컬 검사는 CARLA 서버 없이 실행 가능하다. 이 브랜치의 기존 검증은 Python592건·합성 ROS36사례 PASS이며, 새 설치에서 출력한 `validation.json`의 status와 로그를 별도로 확인한다. 출력 폴더가 이미 있으면 suffix를 바꾼다. 빌드·검사 이후 아래 **연구실 재수집·review·comparison** 절을 따른다. 맵별 CARLA 재시작과 잔여 actor 정리, Epic 옵션은 기존 연구실 절차를 사용하며 수집 명령을 실행했다고 서버가 자동 준비되는 것은 아니다.

## 자료·버전

같은 `/home/jaey/.config/rclone/pp-drive.conf`, remote `gdrive:`, `--drive-shared-with-me`로 다운로드했다. 12/13 요약 세 개는 `/home/jaey/pp_notes/lab_smoke_20261214/archives`, 안전한 추출본은 `extracted`에 보존했다. 6개 capture 모두 시나리오·CSV·이벤트·bridge receipt 해시 검사를 통과했다. raw bag이 없는 요약이며 raw ObjectArray 재생으로 부르지 않는다.

- s2fix SHA256 `2dd5a933f39f1fe527bd11592011592bd4f20c4a4a8023d963ca8a83ccf4005a`
- rt1 SHA256 `c2b1d5b2d6274d7fa4ede41883f22936819c36cb07151d29085efb15c4eaa966`
- rt1half SHA256 `b5062b78d529cd3e640646c8cc88721e80ea4b8958a872d3efc1a2fceec74d59`
- 원본 smoke 요약 16건은 `smoke_original_summary`에 별도 보존했다. 기존 평가·raw를 덮어쓰지 않았다.
- S6 raw 두 개는 `raw_s6/*/bag/bag_0.mcap`, 합계 약7.3GiB. 전체 SHA256이 각 원본 capture manifest와 일치했고 분석 전후 불변을 확인했다. van `33b8fcce3040af58a31dc5a55931f8ea7d7fe368e41be249993dcccbcda3e354`, bus `8e7e9262de9ff976c6b90445002584ad9020d56e870e8073a621f63a1ce0cf2a`.
- capture HEAD는 `726d065`와 작업 중 소스 해시다. rt1 S3의 파일별 source_sha256 전체가 `85cb880` 소스와 일치함을 확인했다. HEAD 문자열만 보고 이전 코드로 오판하지 않았다.
- 추가 `lat_20261213_light.tar.gz`, `det_20261214.tar.gz`도 보존했다. stage 텍스트는 팀원이 산출한 수신 시각 통계/benchmark이며 이 호스트의 재측정값이 아니다.

## 확인된 원인과 수정

| 항목 | 실제 근거·원인 | 변경·남은 검증 |
|---|---|---|
| review INVALID_BOX | 작은 GT를 eligible 선정 전에 box 검사하고, zero-area GT를 ignored IoU에도 넣는 경로 | 영면적을 양쪽 매칭에서 제외, 유효한 작은 GT의 ignored-prediction 정책 유지. 누락 visible_pixels·역전/비유한 bbox는 계속 오류. 별도 재review **16/16 recorded_requires_review**, 시나리오 합격과 별개 |
| S2 held ID | s2fix tick1272 held=1,2, tick1275 새 ID2 확정, tick1321 ID2 해제 후 ID1 고착. 새 ID는 처음 여러 틱 미확정 | 이전 수정의 즉시 reliable 새ID 가정도 보완. clearance용 최신 관측과 최근 reliable 동일성 anchor를 분리. 미확정 기간에 옛 positive clearance는 지우되 동일성 anchor는 최대0.5초만 연결 근거로 사용. 신뢰 가능한 새 실측·1m·위치/이동 연속·후보 유일성 필요. 속도 차는 유한차분 위치 오차를 포함한 변위 기준으로 검사. 이전 후 해제 timer 새로 시작. 단순 timeout 삭제 없음 |
| S7 | 첫 ID1은11812에 OBSERVED_OPPOSITE_SIDE 1초로 해제. 두번째는11918~11919 ID2→3, held2,3. 첫 보행자와 종점 몸 간격 약1mm. 둘째 몸 최소lateral5.631m이므로 경계5.25+0.5m 미충족 | ID 이전은 동일 수정. 원본 YAML 유지. `--cross-distance 10 --crossing-end-spacing .75`는 복사본의 첫/둘째 이동을10.75/10m로 분리한다. 앞 walker의 종점 차단 가능성을 줄이는 독립 시나리오 수정이며 새 실제 궤적 검증 필요 |
| S6 van | 원본240틱 재생에서 기존 띠는 가시 후면을 lateral 약0.3~0.6m만 남김. 높이·점 수를 만족해도 길이2m/폭1m shape에서 탈락. bus의 넓은 후면은 후보 생성 | sparse recovery와 우측 인접 차로가 있을 때 인접 차로 띠를 추가. 기존 도로 가장자리 띠·형상/높이/점수/5틱 정지 gate는 유지. 시나리오명·actor ID 예외 없음. van 후보75000, 실제속도 아래 cap75044, trigger75077. bus 후보82184, cap82231, trigger82272. 고정된 기존 ego 궤적 재생이며 충돌0·정지여유2m 성공은 아직 아님 |
| S6 접촉 | stop tick75113 앞면거리0.738m. 이후 ego 중심 이동약1mm, 보행자는약0.68m 이동해75120 차체거리0. 앞면거리는 여전히0.376m | 앞면의 최단거리와 전방 정지 여유를 혼동하지 않는다. 보행자가 이미 지나치게 진입한 차체 측면에 접촉. 새 사전감속을 CARLA에서 확인해야 함 |
| S1 | 같은 raw bag의 route prefix와 해시 검증된 실제 front-face/속도:1651~1654 **4틱 초과**, 31.995/31.315/30.720/30.195km/h. 첫 center97.974m, front100.425m | buffer_distance2→5m 한 경로만 적용. s_start-4.5 중복 없음. 다른 감소 속도 전이에도 공유됨. 새 실제 진입속도 통과는 미측정 |
| S3 R1 emergency | 실제 CSV에는 **3틱**,11883~11885. source=risk, reason=STOPPING_ENVELOPE_EXCEEDED, supervisor READY, fusion EMPTY_DETECTIONS. 새 provisional 후보8이s94~100m·gap0.20m에서 등장하며 ego94.35m/5.337m/s, preview bound0 | 현재 센서 후보에 대한 Risk 안전 제동 경로는 정상. 입력 누락·보행자·경로 완료가 최초 요청 원인이 아님. 후보가 실제 구조물인지 오군집인지는 S3 raw 점군 대조 미실행. 안전 요청을 제거하지 않음 |

S2 cross10 종점은 실제 보행자 몸 최소 lateral6.132m로 5.75m를 넘었다. S7 둘째의 실패는 판단 해제 조건 완화로 해결하지 않는다. 도로 좌표 평가는 같은 route 설정의 원본 S2 경로 메시지와 bridge GT 형상을 사용한 **평가 전용**이며 온라인 로직에 들어가지 않는다.

실제 몸 전체의 경계 이탈→첫 속도0.2m/s 샘플도 대조했다. S7 첫 보행자는 경계5.25m 이탈11832→재출발11842로 **0.50초**, 추가여유 포함5.75m 이탈11837→11842로0.25초다. 원본 s2fix S2와 S7 둘째는 이탈 후 재출발이 없다. 기존 summary의 restart_first는 그 분석기의 별도 시퀀스 정의이며 여기의 최초 실속도 샘플과 구분한다. 근거 `crossing_exit_restart.json`.

S1 마지막은s211.997m, route215.999991m까지4.003m 남고 LIDAR_CORRIDOR_BLOCKED/OCCLUSION_PREVIEW_BOUND다. 후보는s240.5m 이후이며 실제 정체·곡선 투영은 추가 확인 대상이다. S3 R1 마지막은s99.3037m, 끝까지2.6936m 남고 OCCLUSION_CREEP_BOUND다. 같은 후보 계열·Risk 기억과 관련하지만 비상제동3틱과 뒤의 지속 정지를 같은 사건으로 뭉뚱그리지 않는다. 둘 다 route_finished가 없고 max_ticks 종료이므로 공식 완주로 처리하지 않는다. 대규모 경로 개편을 하지 않았다.

## 처리 시간 해석 갱신

요약6개 실행의800ms 초과26틱 모두 `NO_REQUEST:WAIT_OBJECTS`다(각3/3/3/3/5/9). Fusion의 TRUNCATED_BOX/AMBIGUOUS_DEPTH/LIDAR_DEPTH_DISAGREEMENT/미위치 검출 보류, Risk 대기, Supervisor grace가 동반된다. 정상 cloud 계산 p95는약18.9~21.9ms다. 840ms를 검출기 CPU/GPU 계산시간으로 해석하지 않는다. 시간초과 대기의 정확한 노드 내부 span은 새 계측 재수집으로 확정한다.

half false/true 비교는 두 S2/S3 쌍의 시나리오/소스/모델/half외 설정이 동일함을 확인했다. p95 인지+판단은 S2 **89.10→91.78ms**, S3 **80.94→73.92ms**다. 전체 개선이 일률적이지 않다. 실제 실시간 배율은 기록상0.46~0.49로, 설정1배속과 다르다. 제공된300프레임 detector benchmark는 FP32 평균9.0/p959.4ms, FP16 10.0/11.4ms, TRT5.2/6.7ms다. box 개수 일치300/300은 좌표·신뢰도 동등성 증명이 아니다. 이번에 backend를 바꾸거나 frame을 생략하지 않았다.

계측은 `TROY_PIPELINE_TIMING_DIR=enabled`로 켜며 capture마다 새 디렉터리로 분리된다. wall monotonic·thread CPU·로컬 수신 대기·bridge 전체를 분리하고 중첩/병렬 합산을 하지 않는다. 평균/p50/p95/p99/최대/표본수와 긴 지연 tick 연결을 출력한다. Fusion/검출기/실제 LiDAR worker를 구동하지 않은 합성 ROS 결과로 해당 단계 성능을 채우지 않는다.

## 검증과 실행 gate

필수 검사 `results/smoke_fix_20261214/received_final_checks/validation.json`: **Python592건·합성 ROS36사례 PASS**. 원본 S6은 각각240틱 실제 센서 재생. smoke 재review는 exported records16건이다. 새 CARLA 재실험·충돌 개선·2m 여유·S2/S7 실제 재출발·S1 속도 통과는 **미실행**이다.

코드 커밋: `5a05c98` review/S1, `13a0ba6` 초기 held 이전, `6dea5bd` 미확정ID·복사본 종점 분리, `84b9d38` 실제 점군 기반 G 수정. 최종 소스는 진행 기록의 마지막 커밋과 파일별 해시를 따른다. 중간 prepared-only batch는 수정 전 소스라 실행하지 않는다. `received_02`에 새로 생성한 batch만 사용한다.

최종 코드 기준 `0831a11db02ea523c3e1e659ceb995de388b4d7d`. 그 소스의 파일별 해시가 received_final_checks와 일치함을 확인했다. `/home/jaey/pp_notes/lab_smoke_20261214/received_02/`에 smoke_0p1/rt1_half_false/rt1_half_true 각16개, comparison48 48개를 새로 생성했다. seed1·반복1·cross_distance10·end spacing0.75m. `batch_preparation_received.json`에 code SHA와 예정 rate/half·미실행 상태를 기록했다. S7 `--plan` returncode0, 출력 capture 폴더 미생성도 확인했다.

comparison은 확정 문서의16조건×3방식×seed1×반복1=48회다. 현재 S6 새 충돌/여유, S2/S7 재출발, S1 실속도, S1/S3 R1 완주 제약과 영향 조건 회귀가 남아 있어 **실행 보류**다.

## 연구실 재수집·review·comparison

수정 소스를 연구실의 별도 작업폴더에 적용·빌드한다. C3 모델 hash/native_verified, Epic 서버, 해당 domain의 단독 사용, 맵별 재시작/잔여 actor 정리는 기존 절차를 유지한다. 아래 출력 경로가 이미 있으면 삭제하지 말고 새 suffix로 준비한다.

위 GitHub 설치·모델·빌드·로컬 검사가 선행이다. 과거 로컬 bundle은 `0f09bfa` 시점의 보존용이며 현재 GitHub 안내를 대신하지 않는다. raw bag·모델·인증정보·빌드 출력은 새 게시 변경에 추가하지 않는다.

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export PYTHONDONTWRITEBYTECODE=1 ROS_DOMAIN_ID=97 ROS_LOCALHOST_ONLY=1
export CARLA_ROOT=/home/rvlab/carla TROY_PIPELINE_TIMING_DIR=enabled
# 같은 서버에 다른 실험이 실행 중이지 않은 상태에서 시작한다.
export BATCH="$HOME/pp_runs/integ/smoke_received_fix_20261214_02"
/usr/bin/python3 -B scripts/run_final_matrix.py prepare --suite smoke --seeds 1 \
  --cross-distance 10 --crossing-end-spacing .75 --output "$BATCH"
/usr/bin/python3 -B scripts/run_final_matrix.py run --batch "$BATCH" \
  --carla-root "$CARLA_ROOT" --only s2_8 --realtime-rate .1 --half false --resume
/usr/bin/python3 -B scripts/run_final_matrix.py run --batch "$BATCH" \
  --carla-root "$CARLA_ROOT" --only s7 --realtime-rate .1 --half false --resume
# 위 두 조건 확인 후 실행. 나머지 영향 조건도 같은 batch/설정으로 회귀한다.
/usr/bin/python3 -B scripts/run_final_matrix.py run --batch "$BATCH" \
  --carla-root "$CARLA_ROOT" --only s6_van --realtime-rate .1 --half false --resume
/usr/bin/python3 -B scripts/run_final_matrix.py run --batch "$BATCH" \
  --carla-root "$CARLA_ROOT" --only s6_bus --realtime-rate .1 --half false --resume
/usr/bin/python3 -B scripts/run_final_matrix.py run --batch "$BATCH" \
  --carla-root "$CARLA_ROOT" --only s1 --realtime-rate .1 --half false --resume
/usr/bin/python3 -B scripts/run_final_matrix.py run --batch "$BATCH" \
  --carla-root "$CARLA_ROOT" --only s3_r1 --realtime-rate .1 --half false --resume
/usr/bin/python3 -B scripts/run_final_matrix.py review --batch "$BATCH" \
  --output "${BATCH}_review_01"
# 1배속/half 비교는 별도 batch. 16조건 중 두 조건만 실행한 부분 수집으로 기록한다.
for HALF in false true; do
  RT_BATCH="$HOME/pp_runs/integ/rt1_${HALF}_received_20261214_02"
  /usr/bin/python3 -B scripts/run_final_matrix.py prepare --suite smoke --seeds 1 \
    --cross-distance 10 --crossing-end-spacing .75 --output "$RT_BATCH"
  for SCENE in s3_latest s2_8; do
    /usr/bin/python3 -B scripts/run_final_matrix.py run --batch "$RT_BATCH" \
      --carla-root "$CARLA_ROOT" --only "$SCENE" --realtime-rate 1 --half "$HALF" --resume
  done
done

# 아래는 위 gate를 모두 통과한 후에만 실행한다.
export COMPARISON="$HOME/pp_runs/integ/comparison_received_fix_20261214_02"
/usr/bin/python3 -B scripts/run_final_matrix.py prepare --suite comparison --seeds 1 \
  --cross-distance 10 --crossing-end-spacing .75 --output "$COMPARISON"
/usr/bin/python3 -B scripts/run_final_matrix.py run --batch "$COMPARISON" \
  --carla-root "$CARLA_ROOT" --realtime-rate .1 --half false --resume
/usr/bin/python3 -B scripts/run_final_matrix.py review --batch "$COMPARISON" \
  --output "${COMPARISON}_review_01"
```

로컬 재개:

```bash
cd /home/jaey/programming-project-troy-smoke-20261214
git status --short --branch
cat docs/lab_smoke_received_20261214.md
# 이미 재review한 원본을 다시 실행하려면 다른 새 출력명을 사용한다.
/usr/bin/python3 -B scripts/run_final_matrix.py review \
  --batch /home/jaey/pp_notes/lab_smoke_20261214/smoke_original_summary/smoke_01 \
  --output /home/jaey/pp_notes/lab_smoke_20261214/smoke_rereview_02
```

다음 우선 작업은 연구실에서 새 s2_8→s7→s6_van/bus의 실제 궤적 검증이다. raw S2fix ObjectArray는 요약에 없어서 ID 보정의 현장 성공 판정은 아직 불가하다. 장시간 실행은 --resume으로 성공 capture의 해시를 확인해 건너뛰며, 불완전 capture는 보존하고 새 batch를 쓴다. 사용자 요청에 따라 이 브랜치를 GitHub에 push하고 final-validation 브랜치 대상 Draft PR로 공유한다. PR 병합·main 변경·별도 팀 메시지 발송은 하지 않는다.

원본 센서 재생을 다시 할 때는 ROS와 install을 source한 뒤 아래처럼 전용 reader 환경을 쓴다. 분석 출력은 새 파일명이며 full bag SHA를 위 manifest 값과 대조한다.

```bash
export PYTHONPATH=src/pp_tracking:src/pp_planning:scripts:$PYTHONPATH
/home/jaey/pp_notes/lab_smoke_20261214/analysis_venv/bin/python -B scripts/audit_s6_recorded.py \
  --bag /home/jaey/pp_notes/lab_smoke_20261214/raw_s6/s6_van_seed1_rep1_proposed/bag/bag_0.mcap \
  --frames 240 --output /home/jaey/pp_notes/lab_smoke_20261214/van_raw_resume_01.json
/usr/bin/python3 -B scripts/analyze_received_smoke.py \
  --root /home/jaey/pp_notes/lab_smoke_20261214/extracted \
  --output /home/jaey/pp_notes/lab_smoke_20261214/received_analysis_resume_01
```
