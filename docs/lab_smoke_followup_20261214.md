# 연구실 smoke 후속 — 2026-12-14

**아래 자료 미접근 상태는 과거 체크포인트다. 재인증 후 실제 요약·원본을 분석한 최신 결과와 실행 명령은 [lab_smoke_received_20261214.md](lab_smoke_received_20261214.md)를 따른다. 중간 prepared-only batch는 새 소스와 맞지 않으므로 실행하지 않는다.**

기준 코드 `85cb88022874638b4efa2b8b533a290da45738b3`. 작업본 `/home/jaey/programming-project-troy-smoke-20261214`. 기존 final/closeout 작업본과 원본 실험을 수정하지 않았다. 루트·상위·저장소에서 AGENTS.md는 발견되지 않았다. README 11절과 interface_agreement 6절의 기능 브랜치·파라미터 YAML·상대 리뷰 규칙을 적용한다. main 병합·팀 메시지 발송 없음.

작업 브랜치 `feat/yongjae-lab-smoke-20261214`. 로컬 커밋 `5a05c98`(review·S1 실제 앞범퍼 평가/5m 설정), `13a0ba6`(held ID 이전). 후속 계측·준비·검증 기록 커밋은 `git log`로 확인한다. 마지막 커밋 뒤 소스 변경이 없으면 checks_final의 파일별 해시가 그 코드의 검증 근거다.

## 실행한 검증과 준비

- 8패키지 빌드 성공. 필수 검사 `results/smoke_fix_20261214/checks_final/validation.json` status=passed. Python587건, 합성 ROS35사례(기존34+held ID변경1). 새 직접 회귀13건은 Python587에 포함되며 별도로 중복 합산하지 않는다.
- 계측 활성 상태의 실제 ROS 합성 양보4사례도 통과. `results/smoke_fix_20261214/timing_synthetic/analysis.json`: risk.compute136·risk.base_compute136·supervisor.state_compute136 등9종 stage의 JSONL/통계 생성 확인. 이 합성 입력은 Fusion/검출기/실제 LiDAR worker를 구동하지 않으므로 해당 단계의 현장 성능·840ms 원인을 입증하지 않는다. detector.process는 GPU 완료 장벽을 별도 삽입하지 않은 host 호출 범위다.
- `/home/jaey/pp_notes/lab_smoke_20261214/`에 smoke_0p1(16), rt1_half_false(16), rt1_half_true(16), comparison48(48) **prepared-only** batch를 실제 생성했다. seed1·반복1·cross_distance10 복사본이며 실행0회다. 준비 영수증은 `results/smoke_fix_20261214/batch_preparation.json`. 연구실에서는 아래 명령으로 같은 소스에서 새 batch를 생성한다.
- 첫 ROS 실패는 추가 진단 카운터의 NumPy int64 JSON 직렬화 오류였으며 Python int 변환으로 수정했다. checks_01 실패, checks_02 수정 후, checks_final을 모두 보존한다. 수동 ID검사의 첫 환경 명령은 PYTHONPATH를 덮어써 rclpy import에 실패했으나 ROS 경로를 보존한 명령으로 재실행해 통과했다.

## 자료와 확인 범위

- 원격 heads를 직접 조회: final `85cb880`, control `ef5a29c`, main `ebb0d8f`. 새 팀 시나리오 수정은 해당 원격에 없었다. 로컬 final은 clean이었다.
- `rclone lsf gdrive:pp_share/pp_runs/integ`는 권한 확장 후에도 `invalid_grant`로 실패했다. 토큰 내용은 출력하지 않았다. 연결된 Drive에서 `20261213`, `s2fix` 검색 결과 없음. pp_share는 찾았으나 pp_runs 하위 목록은 비어 있었다. 해당 파일이 없다는 증거로 해석하지 않는다.
- `smoke_01_20261212`, `s2fix_20261213_light.tar.gz`, `rt1_20261213_light.tar.gz`, `rt1half_20261213_light.tar.gz`: **이 세션에서 내용 접근 0건**. 로컬 Downloads/pp_notes에서도 발견되지 않았다. 요약 묶음을 직접 분석한 결과도 아직 없다.
- 사용자 제공 12/12·12/13 수치는 팀원 관측으로 보존한다. raw 검증이나 이번 코드 실행 결과로 표시하지 않는다. 최신 관련 Gmail 알림 검색 결과 없음. PR3은 closed이며 현장 수정 브랜치로 재사용하지 않는다.

## 원인·변경·미해결

1. **review**: 실제 호출은 `run_final_matrix.review_batch → review_capture → review → detection_metrics → evaluate`. GT 전체를 먼저 `box()` 검사하고 ignored GT에도 IoU를 호출하므로 1픽셀/영면적 GT가 실패하는 경로를 코드와 합성 입력으로 재현했다. 메타데이터·유한 좌표·역전 크기는 계속 검증한다. 영면적 GT는 eligible/ignored 양쪽에서 제거하며, 정상 저가시성 GT의 기존 ignored-prediction 정책은 유지한다. 누락 visible_pixels는 오류다. tick/GT ID/제외 사유와 건수를 별도 review 필드로 남긴다. **원본 16/16 재review는 미실행**. recorded_requires_review는 기록 완료이며 시나리오 합격이 아니다.
2. **S2/S7 ID**: tracking_core는 직전 틱에 관측한 상태만 기존 ID로 연결한다. 누락 후 새 ID가 생길 수 있고 held는 옛 ID에 남는다. 추적기 전체의 동일성 정책은 유지했다. TimedObservationYield에서 최근 0.5초·실측 위치 1m·속도 기반 위치 잔차 0.35m·속도차 1m/s·방향 연속·양방향 후보 유일성을 모두 만족할 때 held를 이전한다. 값은 risk YAML에 있다. 옛 held/관측/clear timer는 제거하고 출발측 이력은 보존한다. 새 ID의 실제 관측에서 1초를 다시 센다. 모호하면 정지를 유지하며 identity_evidence를 기록한다. 기존 ID 동작과 sensor/MRM latch는 유지한다. **현장 s2_8/s7 재수집은 미실행**.
3. **횡단거리**: 원본 YAML은 여전히 7m이며 변경하지 않았다. `prepare --cross-distance 10`으로 새 batch 복사본만 수정한다. 적용 대상은 선택 suite에서 cross_distance가 있는 pedestrian/pedestrians 전체(S2/S5/S6/S7/F1)이며, 비보행 S3의 disabled 설정도 유지한다. 시나리오 출발측 lateral은 `occluder lateral + bbox width/2 + side_gap`, 진행은 횡단 지점 도로 right vector의 반대 방향이다. 10m가 모든 실제 도로에서 충분하다고 단정하지 않는다. 실제 출발 lateral과 횡단 방향, 양측 도로 경계를 원본으로 대조해야 한다. 직선·반대편 경계 5.25m·여유 0.5m라면 `cross_distance >= start_lateral + 5.75m`가 필요하다. 연구실 실측 spawn/종점으로 확인한다. 판단 해제 조건 완화 없음.
4. **s6_van**: 미해결. 후보는 높이/전방/도로 가장자리 띠 → 격자·지지점 → 크기/높이/점 수 → 연속5틱 정지 조건을 거친다. inner lane의 좌우 띠와 승합차 가시 표면 관계는 아직 가설이다. 기존 roi/filtered/pending에 finite/height 점 수·support cell 수·탈락 조건별 수·최대8개 탈락 형상·차로 띠를 추가했다. 후보 기준을 넓히지 않았다. bus/van 점군 비교, tick75120 정지 후 접촉의 이동 관계, 2m 전면 여유 모두 raw 대기다.
5. **S1**: `evaluate_zone`는 `boundary-route_s-buffer_distance`로 모든 감소 제한속도 전이에 적용한다. 활성 launch가 같은 zone YAML을 읽는다. 설정 2→5m만 변경했고 s_start-4.5m를 추가하지 않았다. 다른 SCHOOL/RESIDENTIAL/일반 구간의 낮은 속도 전이도 영향 대상이다. 평가에는 실제 front-face 꼭짓점을 해당 bag의 경로에 투영한 `ego_front_route_s`를 추가했다. CARLA y→ROS -y 변환은 평가에만 사용한다. front geometry가 없거나 구간 전체를 지나지 못하면 합격 여부는 null이다. 실제 속도 30.0km/h 초과 틱을 별도 기록한다. **실차량 진입 초과 0틱은 미확인**.
6. **S3 R1**: 2틱 비상제동의 최초 요청 노드·조건과 99.3m 정지의 동일 원인은 자료 부재로 미확정이다. `analyze_lab_smoke.py`가 fusion/zone/risk/supervisor/제어의 동기 tick 전후 기록을 추출한다. 같은 tick 정렬만으로 발행 순서를 단정하지 않는다. S1 212m 정지 역시 정상 종료로 간주하지 않는다. bridge는 `_route_done()`과 실제 속도<0.1m/s가 모두 만족해야 route_finished를 낸다. max_ticks 종료는 완주가 아니다. 두 완주 미확인은 comparison 제약이다.
7. **시간**: fusion core/콜백/입력, zone worker/콜백, risk 전체·base 계산/콜백/입력, supervisor 상태 계산/콜백/입력, detector.process를 선택 계측한다. `TROY_PIPELINE_TIMING_DIR`가 비어 있으면 비활성이다. 활성 수집은 capture마다 별도 pipeline_timing으로 경로를 강제 분리한다. monotonic wall span과 thread CPU, ego 수신→콜백 종료를 구분한다. 마지막 값은 대기+준비+실행을 포함하며 순수 전송 지연이 아니다. 전체 bridge receipt와 run ID/tick으로 연결한다. 중첩/병렬 구간을 합산하지 않는다. 표본수/평균/p50/p95/p99/최대와 긴 지연 주변 spans를 제공한다. **840ms 발생 단계와 병목은 아직 미확정**. DDS 한 방향 전송 시간은 현재 자료로 직접 측정하지 않는다. 실제 실시간 배율 0.46~0.49와 설정 1배속은 다른 값이다.

## 재개·연구실 명령

아래는 수정 브랜치/소스를 연구실의 **별도 작업폴더**에 적용하고 설치·빌드를 완료한 후 실행한다. `/home/rvlab/carla`, Python3.10, Epic 서버, C3 모델 SHA와 native_verified, ROS domain97의 단독 사용을 확인한다. 로컬 노트북 CARLA 설치는 선행 조건이 아니다. batch에는 소스·시나리오 해시, capture에는 코드 HEAD·설정·모델·물리·날씨가 기록된다. 임의 batch 수정·원본 덮어쓰기 금지.

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export PYTHONDONTWRITEBYTECODE=1 ROS_DOMAIN_ID=97 ROS_LOCALHOST_ONLY=1
export CARLA_ROOT=/home/rvlab/carla
export TROY_PIPELINE_TIMING_DIR=enabled

# 먼저 원본을 읽기만 하여 별도 review 출력 생성. 실제 연구실 경로를 사용한다.
/usr/bin/python3 -B scripts/run_final_matrix.py review \
  --batch "$HOME/pp_runs/integ/smoke_01_20261212" \
  --output "$HOME/pp_runs/integ/smoke_review_fix_20261214_01"
# 16/16 recorded_requires_review 확인과 시나리오 검토는 별개다.

# 수정 후 0.1배속: s2_8 → s7 우선. 같은 batch의 --only를 사용한다.
/usr/bin/python3 -B scripts/run_final_matrix.py prepare --suite smoke --seeds 1 \
  --cross-distance 10 --output "$HOME/pp_runs/integ/smoke_fix_20261214_01"
/usr/bin/python3 -B scripts/run_final_matrix.py run \
  --batch "$HOME/pp_runs/integ/smoke_fix_20261214_01" --carla-root "$CARLA_ROOT" \
  --only s2_8 --realtime-rate 0.1 --half false --resume
/usr/bin/python3 -B scripts/run_final_matrix.py run \
  --batch "$HOME/pp_runs/integ/smoke_fix_20261214_01" --carla-root "$CARLA_ROOT" \
  --only s7 --realtime-rate 0.1 --half false --resume
# 이탈 확인 후 1초 이내 실제속도0.2m/s 재출발, s7 두번째 trigger, 안전 여유·충돌·완주를 검토한다.
# 통과 후 같은 batch에서 --only s6_van, s6_bus, s1, s3_r1과 나머지 조건 실행.
# 맵별 서버 재시작·남은 actor 정리는 기존 연구실 절차를 유지한다.
/usr/bin/python3 -B scripts/run_final_matrix.py review \
  --batch "$HOME/pp_runs/integ/smoke_fix_20261214_01" \
  --output "$HOME/pp_runs/integ/smoke_fix_review_20261214_01"

# 1배속 half 비교: 서로 다른 새 batch에 같은 장면/seed/설정 사용.
/usr/bin/python3 -B scripts/run_final_matrix.py prepare --suite smoke --seeds 1 \
  --cross-distance 10 --output "$HOME/pp_runs/integ/rt1_fix_false_20261214_01"
/usr/bin/python3 -B scripts/run_final_matrix.py prepare --suite smoke --seeds 1 \
  --cross-distance 10 --output "$HOME/pp_runs/integ/rt1_fix_true_20261214_01"
# 아래 두 명령은 s3_latest에 대한 짝이다. 같은 두 batch에서 --only s2_8도 실행한다.
/usr/bin/python3 -B scripts/run_final_matrix.py run \
  --batch "$HOME/pp_runs/integ/rt1_fix_false_20261214_01" --carla-root "$CARLA_ROOT" \
  --only s3_latest --realtime-rate 1.0 --half false --resume
/usr/bin/python3 -B scripts/run_final_matrix.py run \
  --batch "$HOME/pp_runs/integ/rt1_fix_true_20261214_01" --carla-root "$CARLA_ROOT" \
  --only s3_latest --realtime-rate 1.0 --half true --resume

# 개별 capture의 exported evaluation/bridge/spans 분석. 출력은 새 파일명.
/usr/bin/python3 -B scripts/analyze_lab_smoke.py \
  --capture "$HOME/pp_runs/integ/smoke_fix_20261214_01/captures/s3_r1_seed1_rep1_proposed" \
  --output "$HOME/pp_runs/integ/s3_r1_timeline_20261214_01.json"
/usr/bin/python3 -B scripts/analyze_pipeline_timing.py \
  --capture "$HOME/pp_runs/integ/rt1_fix_false_20261214_01/captures/s3_latest_seed1_rep1_proposed" \
  --output "$HOME/pp_runs/integ/rt1_false_timing_20261214_01.json"
```

재개 시 이미 성공한 capture는 --resume이 해시를 확인해 건너뛴다. 실패·불완전 capture는 삭제하거나 덮어쓰지 않고 새 batch를 준비한다. 배속/half/계측 활성 설정 변경은 같은 batch에서 거부한다. 계측 쓰기 오류는 주행을 방해하지 않으므로 결과에 기대 단계의 실제 파일·표본이 있는지 확인한다. 무계측 결과로 단계별 최대지연을 채우지 않는다.

comparison의 확정 구성은 `docs/final_handoff_20261209.md` 7절: 같은16조건×3방식, seed1·반복1=48회. 이 단계에서는 **준비만 가능**, 원본 review·S2/S7·S6·S1·S3 R1 안전/완주·영향 조건 회귀가 선행이다. 1배속은 별도 검증 전 comparison 기본값으로 바꾸지 않는다.

```bash
# 선행 검증 통과 후 연구실에서 실행. 기본 확정 배속0.1, half=false로 동일하게 맞춘다.
/usr/bin/python3 -B scripts/run_final_matrix.py prepare --suite comparison --seeds 1 \
  --cross-distance 10 --output "$HOME/pp_runs/integ/comparison_fix_20261214_01"
/usr/bin/python3 -B scripts/run_final_matrix.py run \
  --batch "$HOME/pp_runs/integ/comparison_fix_20261214_01" --carla-root "$CARLA_ROOT" \
  --realtime-rate 0.1 --half false --resume
/usr/bin/python3 -B scripts/run_final_matrix.py review \
  --batch "$HOME/pp_runs/integ/comparison_fix_20261214_01" \
  --output "$HOME/pp_runs/integ/comparison_fix_review_20261214_01"
```

이 호스트 재개 첫 명령은 `cd /home/jaey/programming-project-troy-smoke-20261214 && git status --short --branch`다. 다음은 접근이 복구된 자료의 목록·SHA256·안전한 archive 목록을 먼저 확인하고 원본 밖에 추출한다. 실패한 rclone 실행 환경은 Linux `jaey-Laptop`, 사용자 `jaey`, HOME=/home/jaey, RCLONE_CONFIG 미설정이다. 명시 설정 `/home/jaey/.config/rclone/pp-drive.conf`는 존재하고 remote는 `gdrive:`다. 기본 `/home/jaey/.config/rclone/rclone.conf`는 없으므로 새 터미널의 기본 listremotes 실패와 구분한다. 인증 소유자가 같은 환경에서 `rclone config reconnect gdrive: --config /home/jaey/.config/rclone/pp-drive.conf`를 수행한 뒤 `rclone lsf "gdrive:pp_share/pp_runs/integ" --config /home/jaey/.config/rclone/pp-drive.conf --drive-shared-with-me`로 확인한다. 토큰·비밀키를 공유하지 않는다. 인증 복구 전 파일 접근 완료로 기록하지 않는다. 로컬 검사는 `source /opt/ros/humble/setup.bash && source install/setup.bash && /usr/bin/python3 -B scripts/run_final_local_checks.py --output results/smoke_fix_20261214/resume_checks_01`로 새 출력에 수행한다. 유효한 기존 검사를 이유 없이 재실행할 필요는 없다.
