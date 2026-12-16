> **rules13 재시험 후속:** [12/16 새 분석·최소 수정·미해결 판정](rules13_followup_20261216.md)을 우선한다. 아래 2.75초는 과거 gate 계산이며 새 폐루프에서 재현되지 않았다. 최신 팀원은9537953이다.

# PR #5 rules10/11 후속 수정과 통합 판정 (2026-12-16)

**현재 판정: main 통합 보류, PR #5 Draft 유지.** 간헐 관측 보류의 복귀 조건과 입력 처리 지연 경로는 수정했다. 위치 미확정·잘린 박스 보행자는 자동 제외하지 않는 한계로 채택했다. 따라서 S2 재출발과 보도 아이가 있는 일반 스쿨존 운행은 아직 지원 완료가 아니다. 지속 보류 상태에서 일정 시간이 지났다는 이유로 출발하지 않는다. 이번 수정은 그 한계를 해소했다는 주장이 아니다.

## 기준·원본

- PR #5 기준 e8fdcbdc53e0c9d938d06a138912cf3a78fea555, PR #4 c06f752dfd6f908f057914642dacab7e69a60a26.
- rules10 결합본 d16e6cb49ccb2d6013f5e44328e0caa39e649908 = 팀원26364db + PR5. rules11은 팀원ce168e47e39f6cda2b83aacce0448f5a92b56323, **PR5 미포함**.
- 공유 `pp_share/pp_runs/integ/rules10_pr5_20261215` 5실행, `rules11_20261215` 2실행의 capture/bridge/CSV를 직접 받았다. 로컬 원본은 `/home/jaey/pp_notes/pr5_revision_20261215/rules10`, `rules11`. 원본 수정 없음.
- [소형 분석](../results/pr5_revision_20261216/lab_analysis.json)에 7실행의 입력 SHA256, 지연·정지 진단·복귀 gate 재계산을 기록했다. 실제 센서 재융합·새 CARLA 주행은 0회다. 원본 bag/영상은 이 수신 자료에 없다. 이 호스트에서 CARLA 설치·GPU도 확인되지 않았다.
- 기존 미커밋 결합 작업본 `/home/jaey/programming-project-troy-combined-20261215`는 보존했다. 새 호환성 검증본은 `/home/jaey/programming-project-troy-pr5-review-20261216`, d16e6cb에 ce168e4를 merge한 뒤 이번 변경만 적용했다.

## 요청별 결정

| 요청 | 반영·결정 | 검증 경계 |
|---|---|---|
| 간헐 보류에도 복귀 | 연속25틱을 50틱 창/정상80%/끝3틱/최소2.45초로 교체 | 단위·ROS 및 저장 입력 gate 재계산, 새 차량 운동 미검증 |
| S2 가장자리 잘린 박스 | 시간·잘림만으로 제외하지 않고 한계로 문서화 | 지속 TRUNCATED_BOX는 속도0 유지, 실제 S2 미출발 해결 아님 |
| 보도 위 위치 미확정 아이 | 보도라는 GT·화면 방위만으로 정지 근거에서 제외하지 않음 | 확인된 경로 밖 관측 기준은 아래, 미확정 경우 운행 한계 |
| p95 증가와 새 stage 포함 여부 | 원래 PJ 정의 유지 확인, 구간별 분석 추가, 입력 도착 즉시 drain | rules10 node span 비활성, 개별 노드 원인·수정 후50ms 미측정 |
| main 채택·순서 | 현재 보류. 선행85cb880 → PR4 → 수정PR5 → 팀원ce168e4 | 각 단계 리뷰·빌드·핵심 CARLA gate 필요 |

## 복귀 조건·근거

`observation_recovery_ticks=50`은 이제 **창 크기**다. `observation_recovery_ratio=.8`, `observation_recovery_tail=3`, `observation_recovery_seconds=2.45`, `observation_stopped_speed=.1`을 함께 덤프해 확인한다. 예전 YAML의25만 남겨 쓰지 않는다.

정지 속도0~0.1m/s에서 같은 세션의 tick과 stamp가 증가하는 연속50틱을 모은다. 최근 창 안에 완전한 현재 입력·비상 아님이40틱 이상이고, 마지막3틱도 정상이며, 첫~끝 stamp 간격이2.45초 이상이면 복귀 gate를 해제한다. 보류 틱도 창에는 남되 정상으로 세지 않는다. 보류마다 전체 창을 지우지 않는다. 이동·tick 누락·250ms 초과 시간 간격은 창을 초기화한다. 중복·과거 tick은 이력을 추가하지 않는다. 실제 입력 손실·헤더 오류는 정상 이력이 아니다.

이 조건은 정상 비율이 약80%인데 최장 정상 구간이19틱이었던 관측에 대응한다. 20Hz에서 과거25틱=1.25초보다 긴 약2.5초를 보며, 허용 보류 수는 창당 최대10틱이다. 마지막3정상틱은 단일 정상 프레임만으로 출발하는 것을 막는다. **80%는 이번 재현을 위한 개발 기준이며 안전 확률이나 검증된 표준값이 아니다.** 충분한 정상 관측이 없는 경우의 유한 시간 출발은 보장하지 않는다.

현재 틱이 보류면 여전히0속도 요청이다. gate 해제는 기존 보행자 held ID·규칙 정지·가림 위험·Health·estop·충돌·MRM/MRC를 해제하지 않는다. 다시 보류가 오면 즉시0속도 요청과 새 창을 시작한다. 따라서 반복 오검출이 계속되면 재정지가 발생할 수 있으며, 실제 완주/승차감 성공은 새 폐루프 시험으로 판단해야 한다.

저장된 rules10 입력과 기록된 속도 정규화를 사용한 **gate만의 재계산**:

| 실행 | 최초 정지 보류 뒤 첫 해제 | 해제 tick |
|---|---:|---:|
| lap290_a | 2.75초 | 2574 |
| lap290_b | 2.75초 | 43785 |
| s2_norule / s2_rule | 없음 | 지속 보류 |

이는 새 차량의 이동을 재생한 결과가 아니다. 과거Risk의 RECOVERING 행에서 완전 입력 여부를 추정한 gate 분석이며, 기존 기록된 Supervisor/Risk의 음수 미세속도 정규화(.2m/s)를 사용했다. 입력이 동일하다는 조건하의 복귀 가능성만 보인다. 새 Risk/센서 연산·held 해제·완주 성공으로 세지 않는다.

## 자차 경로 밖 보행자 기준과 남는 한계

**확정 위치가 있는 보행자:** 기존 현재 tick/stamp의 3D 위치·품질·경로 투영·도로 가장자리 근거를 사용한다. 기본 자차 경로 띠는 `ego_half_width1.0 + pedestrian_radius.3 + lateral_margin.2 = 1.5m`다. 기존 해제 여유.5m와3초 예측·안쪽 진입/도로 진입 의도를 함께 검사한다. 기존 held ID는 신뢰할 수 있는 경로 밖 양의 관측과 기존 해제 시간/ID 연속성 기준으로만 해제한다. `abs(lateral)>2m` 하나로 필터링하지 않는다. 현재 코드의 PresentationYield는 바깥 위치에서 작은 안쪽 속도 잡음만 허용하는 조건도 갖고 있다.

**위치가 미확정인 보행자:** `LIDAR_DEPTH_DISAGREEMENT`, `INSUFFICIENT_POINTS`, `AMBIGUOUS_DEPTH`, `TRUNCATED_BOX`는 측면거리를 확정하지 못한 근거다. 화면 가장자리·검출 박스 중심·오래된 anchor·정지 지속 시간으로 차도 밖이라고 단정하지 않는다. 굽은 경로에서는 현재 화면의 옆 방향도 미래 자차 경로와 교차할 수 있다. 따라서 이런 검출은 명시적 ObservationHold/속도0으로 남기며, 빈 ObjectArray나 안전한 관측으로 바꾸지 않는다.

현재 bbox/legacy Object 계약에는 위치 오차 구간이나 **박스 전체의 방위 원뿔이 향후 자차 경로와 교차하지 않는다는 검증된 근거**가 없다. 방위만으로 제외하려면 센서·TF·경로가 현재이고, 잘림으로 보이지 않는 영역까지 포함한 광선 구간 전체가 차량 폭·보행자 크기·모델 오차·예측 시간의 보행자 이동 범위로 확장한 경로와 분리됨을 증명해야 한다. 센서 확인 없는 GT/시나리오의 sidewalk 태그는 제어 근거로 쓰지 않는다. 이번에는 이 증명 없는 제외를 구현하지 않았다.

**S2와 rules9/11은 지원 한계다.** PR5를 적용하면 rules11의 침묵/래치가 명시적 정지로 바뀔 수 있으나 자동 재출발은 보장하지 않는다. PR5 미포함인 rules11에서 PR5가 실패했다고 주장하지 않으며, 지속보류 ROS로0속도/래치없음만 확인했다. 보도 아이가 상시 있는 스쿨존 운행을 완료로 평가하거나 시연 필수 조건을 소품 전용으로 몰래 바꾸지 않는다. 소품 전용97.6초와 S6의46.6초는 각각 그 구성의 기존 결과일 뿐이다. 일반 스쿨존 지원을 필수로 유지하면 이 한계를 해결한 뒤 통합 gate를 통과해야 한다.

## 지연 원인·수정·계측

`perception_judgment_start_ns`는 카메라/LiDAR 발행 직전, 끝은 현재 tick 명령을 받은 뒤다. 기존/새 PJ는 발행·변환/visibility·명령 대기를 포함한다. sensor_wait와 control_apply는 밖이다. 새 stage 시각은 기존 구간을 분해하며 정의를 늘리지 않는다. `publish_conversion_visibility + after_publish_to_command = PJ`는 **같은 행에서만** 성립하고 각 p95를 더하지 않는다.

| rules10 실행 | PJ p95 ms | 발행/변환/visibility p95 | 발행 뒤 명령까지 p95 |
|---|---:|---:|---:|
| lap290_a | 84.485 | 31.684 | 56.348 |
| lap290_b | 86.983 | 33.235 | 57.533 |
| s2_norule | 77.110 | 24.378 | 56.250 |
| s2_rule | 88.206 | 26.761 | 63.400 |
| s6_rule | 83.451 | 29.910 | 58.320 |

5실행 capture 모두 `pipeline_timing.enabled=false`이며 수신 원본에 node span 파일이 없다. 따라서 decorator JSONL 계측이 이 증가를 유발했다는 설명은 성립하지 않는다. bridge의 몇 차례 시각 조회 비용은 포함되지만 그 비용이 증가분이라는 인과관계는 측정하지 못했다. 이전74~78ms와의 차이를 Fusion/검출기 연산 증가로 특정할 자료도 없다. 단계별CPU/전달/스케줄링을 역산하지 않는다.

rules11 lap_kids의 PJ p95는829.591ms다. Risk 응답이 있는 행의 p95는60.001ms, 없는 행은830.177ms다. WAIT_OBJECTS와 Supervisor reply_timeout.8초 경로가 관측되므로 긴 꼬리는 응답 대기와 일치한다. 이것을 검출기 추론830ms라고 부르지 않는다. 그 내부 단계는 미계측이다.

수정한 지연 경로:

1. Fusion 센서 도착, Risk ego/zone/objects/health 도착 시 즉시 `drain()`을 시도한다. 현재 입력이 갖춰졌는데 다음10ms 타이머를 기다리는 구간을 줄인다. deadline/TF 대기는 기존 타이머를 유지한다. Risk terminal Fusion 도착 시 기존 즉시 처리도 유지한다.
2. node span 활성 시 이미 끝난 tick의 유휴 타이머 callback은 기록하지 않는다. 실제 활성 callback/core/worker는 계속 기록하며 예외와 제어 결과를 보존한다.
3. 분석기는 tick **및 stamp**로 span을 연결하고 원래 PJ p95/>50ms율·노드 계측 활성 여부·span 수·직렬 구간을 구분한다.

50ms 달성과 감소량은 **미검증**이다. 같은 최종 소스·scenario SHA·C3 SHA·Epic·seed·half·설정 rate/실제 rate에서 계측off/on을 별도 출력으로 수집한다. 최소 원래 버스290 lap·S2·S6·소품/아이 조건을 유지하고, 활성 시 detector/Fusion/Risk/Supervisor wall/threadCPU를 수집한다. 서로 겹치는 구간·평행 노드의 p95를 합산하지 않는다.

## main 통합 순서·필수 gate

현재main은ebb0d8f이고85cb880 선행 구현을 포함하지 않는다. PR3은닫혔고병합되지 않았다. 그러므로 PR4→PR5→팀원만으로 선행 구현의 리뷰가 생략되면 안 된다.

**확정한 적용 순서:** 선행 final-validation85cb880 리뷰/통합 → PR4(c06f752) → 이번 수정 포함PR5 → 팀원ce168e4. 각 단계의 base를 직전 통합 결과로 정리한다. PR4/5는stacked Draft다. ce168e4는26364db의후속이며 보고 시점의최신이므로 오래된SHA를 최종팀원본으로 쓰지 않는다. bridge 충돌은 sensor_wait_end_ns 계측과 `_maybe_lane_change(stamp, frame)`를 순서대로 모두 보존한다. 새 결합검증본은 연구실d16e6cb의 이 해결을 계승했다.

현재는 main을 변경하지 않는다. 실주행 재출발/일반 스쿨존 한계·성능 gate가 남았으며 상대 리뷰도 필요하다. 단순 LATCH0·READY·수집exit0은 통합 합격 근거가 아니다.

재시험은 원본 조건의 버스290 lap2회, S2 rule끔/켬 각각 실제 재출발, S6회귀, 소품전용/보도아이11명, 시작점 옆 보도아이 rules9를 별도batch로 수행한다. 충돌0·30km/h 이하·감속p95·완주·정지 후 실제0.2m/s 이상 지속 재출발·PJ p95/>50ms율을 함께 확인한다. 지속보류 한계가 남으면 해당 조건은 불합격으로 남긴다. 센서고장·estop·보행자 재진입·ID이전·실제손실11틱래치 보호도 유지해야 한다. 비교48은 이 선행gate 이후다.

## 재실행 명령

소스와 C3/ROS 환경은 기존 [설치 안내](lab_team_fix_20261215.md)를 사용하되 이 문서의 복귀 파라미터를 우선한다. 최종 결합본에서 새 이름의 출력만 사용한다.

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export PYTHONDONTWRITEBYTECODE=1 ROS_LOCALHOST_ONLY=1
/usr/bin/python3 -B scripts/run_final_local_checks.py --output results/pr5_revision_20261216/checks_new
/usr/bin/python3 -B scripts/check_observation_hold_ros.py --rule --output results/pr5_revision_20261216/rule_ros_new.json
/usr/bin/python3 -B scripts/check_hold_pipeline_ros.py --partial --rule --output results/pr5_revision_20261216/pipeline_new.json
/usr/bin/python3 -B scripts/analyze_pr5_lab_revision.py   --root /home/jaey/pp_notes/pr5_revision_20261215   --output results/pr5_revision_20261216/lab_analysis_new.json
```

실주행 활성 계측에는 기존 capture 명령 앞에서 `export TROY_PIPELINE_TIMING_DIR=enabled`를 설정한다. 비활성 대조는 `unset TROY_PIPELINE_TIMING_DIR` 후 같은 조건의 새 출력으로 수집한다. 기존 rules7 버스290 scenario SHA `8e53d921af31712748475f55f1b1cf8129a3cc0ad078e4b58d9672be0d842b7e`를 유지한다. 노드 재시작 후 덤프에서50/.8/3/2.45/.1을 확인한다. 이전 보류/고장 래치는 새 코드의 운영자 리셋으로 취급하지 않는다.

## 로컬 검증과 재검토

- 8패키지 빌드 성공. `checks_final/validation.json`의19검사 PASS, Python609건과기존합성ROS36사례 PASS.
- 새보류ROS18사례 PASS: 연속25정상이 불가능한4정상/1보류에서도복귀, 지속잘림/보도불확정은정지유지, 이동중복귀금지, 충돌/Health/estop/손실/과거·중복/상충헤더 보호.
- Fusion/Risk 타이머를 중단한 합성센서16틱 pipeline PASS. C3추론·실제차량운동·실제bag 재융합 시험 아님.
- 초기 지연분석 단위검사3건은 읽기전용 임시폴더제한으로 실패했고, 쓰기허용 후3/3 PASS. 코드결함과구분했다.
- 최신ce168e4 결합본8패키지빌드37.8초·rule경로18사례·규칙코어전체PASS. 실제부분Fusion→rule_risk→Supervisor 경로도타이머없이16틱PASS. 기본pipeline16틱과별도실험이다.
- 두 번째 검토 완료: PJ시작점불일치거부를보완하고tick/stamp연결·실제부분Fusion/rule경로·전체diff·파라미터/문서일치·안전우회없음·기존작업보존을확인했다. 최종19검사소스해시와현재소스일치, 이번수정11파일의기본/결합본바이트일치확인. 지연분석최종4사례PASS.
- [최종 검증 영수증](../results/pr5_revision_20261216/verification.json), [전체 검사](../results/pr5_revision_20261216/checks_final/validation.json). 최초검사·합성평가fixture·최종상세로그는`/home/jaey/pp_notes/pr5_revision_20261215/local_verification`에보존했다. Git에는검증manifest와소형요약만포함한다. 원본bag/모델/인증정보는Git에추가하지않았다.
- 온라인코드수정·문서화·가능한로컬검증완료. S2/보도위치미확정한계와새CARLA/50ms미검증은남으며main통합보류다. 작업브랜치의로컬커밋만남기고push/PR댓글/병합은실행하지않는다.
