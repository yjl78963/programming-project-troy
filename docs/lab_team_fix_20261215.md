> **2026-12-16 갱신:** 이 문서는 PR5 최초 버전의 기록이다. 현재 복귀 조건·보도/잘린 박스 한계·지연 분석·main 통합 판정은 [rules10/11 후속 수정](pr5_revision_20261216.md)을 우선한다. 연속25틱 조건은 현재 조건이 아니다.

# 12/15 연구실 설치·원본 재생·재주행 안내

원인·코드/검증 범위는 [수정 보고](team_response_yield_20261215.md). 현재 새 CARLA0회이며 실제 재출발·충돌/정지여유·50ms 달성은 미검증이다. 이용재 쪽 커밋/검증을 설치한 뒤 김재원이 실제 주행, 이용재가 원본과 결과를 대조한다. 일정 확약은 없으며 **12/16 main 통합 전에 우선 시험할 시각은 협의 필요**다. 비교48회는 선행 gate가 남아 실행 보류다.

## 새 폴더 설치·결합

기존 연구실 작업폴더를 덮어쓰지 않는다. C3/ROS2 Humble/CARLA0.9.15/Epic 설치·모델SHA/native_verified 검사는 [기존 설치 안내](lab_smoke_received_20261214.md)의 모델·의존성 절을 그대로 사용한다. 기존 C3 SHA는ef2e6fe4712e7d8cf3b3f1d1a02fc4f1e477845d972452670aecbb89aed98c41이다.

```bash
git clone --branch feat/yongjae-response-yield-20261215 \
  https://github.com/yjl78963/programming-project-troy.git "$HOME/troy-team-fix-20261215"
cd "$HOME/troy-team-fix-20261215"
git rev-parse HEAD
git fetch origin
git show --no-patch --format=fuller 26364db4aae83c1b961079517124103fc44d01be
git merge --no-edit 26364db4aae83c1b961079517124103fc44d01be
```

이 merge는 연구실 별도 폴더의 결합 시험용이며 main/팀원 원격에 push하지 않는다. 평가 시각 삽입 한 곳에서 충돌할 수 있다. 다음 두 줄을 이 순서로 모두 남기고 marker만 제거한다. 팀원 차로 변경 구현을 삭제하지 않는다.

```python
            sensor_wait_end_ns = time.monotonic_ns() if self.evaluation_capture else None
            self._maybe_lane_change(stamp, frame)
```

이 알려진 충돌을 해결했다면 `git add src/pp_bridge/pp_bridge/bridge_node.py && git commit --no-edit`로 결합 소스HEAD를 확정한다. 다른 충돌은 내용과 영향을 확인해 기록한다. 이번 로컬 결합본은8패키지 빌드와 rule_risk14사례를 통과했다. 원격팀원SHA가 더 갱신되면 새 변경과 소스 해시를 따로 기록한다.

```bash
source /opt/ros/humble/setup.bash
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
colcon build --symlink-install --base-paths src --event-handlers console_cohesion+
source install/setup.bash
/usr/bin/python3 -B scripts/run_final_local_checks.py --output "$HOME/pp_final_runs/teamfix_20261215/local_01"
/usr/bin/python3 -B scripts/check_observation_hold_ros.py --rule --output "$HOME/pp_final_runs/teamfix_20261215/rule_ros_01.json"
/usr/bin/python3 -B scripts/check_hold_pipeline_ros.py --output "$HOME/pp_final_runs/teamfix_20261215/pipeline_ros_01.json"
/usr/bin/python3 -B scripts/check_rule_stop_core.py
```

출력 경로가 이미 있으면 새 suffix를 사용한다. 현재 노드 실행 중인 ROS domain과 분리한다. sim 시간이 역행하면 전체 노드를 재시작한다. 원래 영구 잠금 상태는 새 코드가 자동 해제하지 않는다.

## 원본 자료와 먼저 실행할 시험

이번 호스트 `/media/jaey`에 외장 디스크가 없고 `pp_archive` 원본이 없었다. `/media/root`는 권한 없음이며 원본 존재를 가정하지 않는다. 공유 Drive에는 rules6/7/8의 소형 요약만 확인했다. 연구실 외장 하드의 **pp_archive/2026-12_bags/rules7_20261215/lap_rule/bag**을 직접 확인한다. capture.json의 bag_sha256과 일치시킨 뒤2289~2303을 포함해 동일 tick/stamp의 이미지/CameraInfo/LiDAR/검출/TF/ego/health/zone을 새 판단 코드로 재생한다. GT는 평가 전용이다. Risk/명령 토픽을 기존 기록 그대로 재발행한 것을 새 판단 재계산으로 세지 않는다. 결과에는 재계산한 request/status/target와 기존 입력 손실을 분리한다. 원본 접근·재생 담당 김재원, 분석 이용재, 시점은 협의 필요다.

| 우선 시험 | 조건/필수 확인 | 담당·예정 |
|---|---|---|
| S2 원래 재현 | 같은 s2_parked_crossing.yaml, rule false, rate0.1와1.0 별도 출력. trigger→crossing 종료→held/release/identity→실제 속도0.2 재출발. ID 유지/변경·안쪽 복귀·다른 보행자 확인 | 김재원 수집/이용재 분석, 통합 전 협의 필요 |
| S6 기존 완료 회귀 | s6_school_bus.yaml/rule true. 기존46.55초/충돌 관측0·3초 정지·최고2.30m/s는 이전 자료이며 새 코드 결과로 재확인 | 동일 |
| 문제 한 바퀴 | **rules7 저장 scenario.yaml의 버스290**, 이어서 rules8 원본 scenario.yaml의362를 각각 별도 batch. 최신 Git lap_town10.yaml은362여서 원래290 재현 대체 불가 | 동일 |
| S1 buffer5 | 기존 원본 시나리오·현재 buffer_distance5 유지. 실제 앞범퍼 학교진입<=30km/h·route_finished·정지 여유 확인 | 김재원/이용재, 핵심 회귀 뒤 협의 필요 |
| S7 | 원본 s7_consecutive.yaml의min_speed1.0과 현재 행렬의s7_consecutive_final_restart.yaml의0.2를 분리. 첫 재출발·둘째 trigger/재제동/재출발, 원래 기준을 임의 대체하지 않음 | 두 사람이 최종 조건 리뷰, 시점 협의 필요 |
| 비교48 | 기존 received_02와 같은 시나리오SHA48/48,16조건×3방식×seed1×반복1. 모든 선행 gate와 비교조건 검토 뒤 | 김재원 실행/이용재 분석, 협의 필요 |

원래 S2 시나리오는 이번 브랜치와 rules7 원본SHA(c454aee3c93db622419574b8b1386225895b46d4adf291347b29aa21c0383e95)가 같다. 버스290 시나리오는 연구실의 원래 rules7 출력에서 복사하거나 pp_share/pp_runs/integ/rules7_20261215/lap_rule/scenario.yaml을 가져와 **바이트 그대로** 사용한다. 원본SHA256은8e53d921af31712748475f55f1b1cf8129a3cc0ad078e4b58d9672be0d842b7e다. 최신362를290으로 편집해 원본이라고 부르지 않는다. `SRC_RULES7`은 그 실제 저장폴더에 맞춘다.

```bash
export TROY_PIPELINE_TIMING_DIR=enabled
export SRC_RULES7="$HOME/pp_final_runs/rules7_20261215"
/usr/bin/python3 -B scripts/run_rule_capture.py --case custom --scenario scenarios/s2_parked_crossing.yaml \
  --rule-stops false --realtime-rate .1 --half false --render-quality Epic --carla-root "$HOME/carla" \
  --output "$HOME/pp_final_runs/teamfix_20261215/s2_0p1_01" --video
# 위와 같은 조건으로 realtime-rate 1, output s2_rt1_01을 별도로 수집한다.
/usr/bin/python3 -B scripts/run_rule_capture.py --case custom --scenario scenarios/s6_school_bus.yaml \
  --rule-stops true --realtime-rate .1 --half false --render-quality Epic --carla-root "$HOME/carla" \
  --output "$HOME/pp_final_runs/teamfix_20261215/s6_01" --video
/usr/bin/python3 -B scripts/run_rule_capture.py --case custom --scenario "$SRC_RULES7/lap_rule/scenario.yaml" \
  --rule-stops true --realtime-rate .1 --half false --render-quality Epic --carla-root "$HOME/carla" \
  --output "$HOME/pp_final_runs/teamfix_20261215/lap_bus290_01" --video
```

먼저 각 명령에 `--plan`을 붙여 파일·실행옵션을 확인할 수 있다. 이때 수집폴더는 만들어지지 않는다. CARLA Epic 서버/맵/남은 actor 정리는 기존 연구실 절차를 따른다. actual rate는 설정 rate와 별도로 기록한다. Risk 파라미터 `observation_recovery_ticks=25`, `observation_stopped_speed=0.1`, 기존 supervisor grace10/.5/recovery5, rule 경로의lane_obstacle=True, S1 buffer5, C3모델SHA를 각 capture 파라미터에서 확인한다. 규칙 경로 필수 옵션·기본 구성의 중앙차량 미지원은 수정 보고 참조.

## review·시간·공유

```bash
/usr/bin/python3 -B scripts/evaluate_final_carla_capture.py --capture "$HOME/pp_final_runs/teamfix_20261215/lap_bus290_01" \
  --output "$HOME/pp_final_runs/teamfix_20261215/lap_bus290_review_01"
/usr/bin/python3 -B scripts/analyze_pipeline_timing.py --capture "$HOME/pp_final_runs/teamfix_20261215/lap_bus290_01" \
  --output "$HOME/pp_final_runs/teamfix_20261215/lap_bus290_timing_01.json"
```

이미 평가파일이 있으면 평가기의 출력 옵션을 확인해 새 출력폴더를 사용한다. `--help`로 해당 버전 CLI를 확인한다. 실제 안전/완주 판정은 review 원본·이벤트/충돌 로그 완전성·정지 이후 접촉·실속도·정지여유로 판단한다. 정상 보류가정지 요청으로 이어지고 **25틱 정상 확인 전 실제 재가속이 없는지**, 실제 고장/estop/MRM은 운영자 리셋 없이 풀리지 않는지 확인한다.

계측은 mean/p50/p95/max/>50ms율과 Risk응답누락을 함께 비교한다. 별도 같은 시나리오·Epic·rate·model·half/seed의 수정 전후를 사용한다. 새로운 stage_times가 없는 옛 자료는 sensor_wait/publish 세부 시간을 역산하지 않는다. 새 bridge stage와 detector/Fusion/Risk/Supervisor wall/threadCPU는 중첩/병렬 합산하지 않는다.

이용재 로컬에는 새 smoke16/비교48이 `/home/jaey/pp_notes/team_20261215/batches`에 prepared-only로 있다. [준비 영수증](../results/team_fix_20261215/batch_preparation.json). 연구실에는 최종 결합HEAD에서 다시 준비한다.

```bash
/usr/bin/python3 -B scripts/run_final_matrix.py prepare --suite comparison --seeds 1 --repetitions 1 \
  --cross-distance 10 --crossing-end-spacing .75 --output "$HOME/pp_final_runs/teamfix_20261215/comparison48_01"
# 선행 gate/최종 조건 승인 뒤 run --batch ... --carla-root "$HOME/carla" --realtime-rate .1 --half false
```

10/.75는 기존 received_02의48개 시나리오SHA를 그대로 재현하는 값이다. 공식 S7의 별도 평가를0.2 trial로 대체하지 않는다. 성공기준을 바꿔48회 전체 통과로 처리하지 않는다. 새 bag·영상·큰 span로그는 pp_share/pp_runs/integ/teamfix_20261215/<새batch>에, Git에는 경로·해시·소형 요약만 올린다. 팀원에게 메시지는 자동 발송하지 않았다.
