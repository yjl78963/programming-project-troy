# 11/10 새 발표 전 요청: 크리프 먼저, LiDAR 후보 다음

근거: [19시 직전 최신 PR 요청](https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6764116643). 4bd1995의 응답 누락 정책은 실제 연구실 실행에서 복귀/11번째 latch가 보고됐다. 새 요청은 S3의 가림 상한 정지를 풀기 위한 1m/s 크리프, 다음으로 지도 가림 차량 후보를 LiDAR 후보로 바꾸는 것이다. D(반복 짧은 누락), E 2단계(가림 뒤 가시성), G(R1/R2 깊이 모호성), B/C는 발표 뒤다.

## 선택과 보존 범위

- 기본 `occlusion_creep:=false`, `occluder_source:=map`은 이전 동작이다. 새 launch wrapper만 옵션을 추가하며 팀의 integ.launch/context/risk_ctx/fusion_ctx 네 파일은 보존한다.
- `occlusion_creep:=true`: Risk의 새 추가 모듈이 `occlusion_creep_speed=1.0`을 선언한다. 직접 모듈을 쓰면 기본값은 0이다. 옆 가림(lateral_gap>0)만 정지 가능 상한과 1.0의 큰 값을 쓰고 stoppable/emergency 판정도 같은 상한을 따른다. 경로를 가로막는 후보, 보행자 판단/소실 기억, 규칙 정지, TTC, 유효성/health 검사는 우선한다.
- `occluder_source:=lidar`: 새 Zone 모듈이 실제 PointCloud2와 TF, Ego/지도 경로·구간을 받는다. **장애물 지도나 /sim GT를 구독하지 않는다.** 기존 평지/base_link z=0 가정과 지도 경로/차도 폭은 유지하며 지면 추정·차량 의미 분류·가림 뒤 가시성 판정이 추가됐다고 주장하지 않는다.
- 보호된 Risk 제공자의 zone_config/rear buffer는 기존 지도 문맥을 유지한다. 해당 로그의 source=map을 LiDAR 후보가 지도에서 왔다는 뜻으로 해석하지 않고, 후보 출처는 새 Zone 파라미터와 /planning/occluder_status로 확인한다. 센서가 후방 가시성을 입증했다는 새 주장도 하지 않는다.
- 높이 0.3–2.5m, 전방 0–60m, 도로 양 가장자리 바깥 0.5m~안쪽 1.5m 띠의 점을 0.5m 격자로 연결한다. 길이≥2m, 수직 높이≥1.2m, 점 6개 이상, 5개 연속 틱 동안 위치 변화<0.3m인 클러스터를 후보로 쓴다. 위치 추적은 전방 ROI에 가까운 면이 잘릴 때 흔들리지 않도록 먼 종방향 끝과 횡방향 중앙을 사용한다.
- 확인된 후보의 좌표·ID는 작은 센서 흔들림에 고정하고, 현재 cloud가 유효한 동안 관측된 정적 후보를 원래 rear buffer 범위까지 보존한다. 이력은 시각/틱 불연속·경로 변경에 초기화한다. 한 프레임을 재전송해 5틱으로 세지 않는다.
- 정지 판정 대기 중에는 빈 ZoneInfo를 만들지 않고 현재 zone 속도 0 요청만 낸다. Risk는 아직 모르는 상태이므로 응답 누락 정책이 정지를 유지한다. LiDAR 모드는 `response_grace:=true`와 함께 시험한다. LiDAR/TF/경로가 없거나 cloud가 비어 있거나 잘못되면 지도 후보로 자동 복귀하지 않는다.

## 팀원 기존 통합 환경에서 순서대로 실행

새 배포 커밋의 추가 설치기를 적용한 뒤 다음을 먼저 실행한다.

```bash
P0_PYTHON=/usr/bin/python3 bash scripts/run_occlusion_trials_checks.sh
```

순수 로직 18개(크리프)·16개(LiDAR), ROS 연결 16개를 검사한다. 완료 표시는 `OCCLUSION_TRIAL_CHECK_PASS`다. 출력된 HTML/summary/로그를 보존한다. 검사는 합성 센서·보행자·지도이며 실제 S2/S3나 실제 1m 후보 오차 검증이 아니다.

그 다음 기존 성공한 전체 실행 명령에 아래 선택만 추가/교체한다. 기존 controller:=own, conf 0.7, 0.1배속 락스텝, seed 1, half/model 등 나머지 인자를 유지한다.

1. S3 proposed에서 `response_grace:=true occlusion_creep:=true occluder_source:=map` → 실제 가림 앞 정지 대신 크리프 진행·완주 여부와 제어기의 1.0m/s 추종을 확인한다.
2. 같은 S2 4.5/14m에서 보행자 양보가 크리프보다 우선해 정지하는지 확인한다.
3. 위 지도+크리프 결과를 보존한 뒤 `occluder_source:=lidar`만 바꾸어 S3/S2/R1/R2를 비교한다. `/planning/occluder_status`의 좌표를 같은 tick의 지도 후보와 대조해 각 s_start/s_end/lateral_gap의 실제 오차≤1m를 확인한다. 현재 이 목표의 실제 통과 여부는 미확인이다.

새 진단 topic `/planning/occluder_status`, TF와 필요한 LiDAR 원본도 기존 전체 녹화에 포함한다. 별도 관측 bag만으로 원본 기록이 완전하다고 가정하지 않는다. 후보 source, flags, trial 커밋과 실제 controller가 반영된 control **bf12c9e**를 결과에 적는다.

## AEB 14m 제동 중 누락 원인 확인

팀 보고는 차량이 721163에 정지한 뒤 721166에 아이가 접촉해 충돌 이벤트가 생겼다는 내용이다. 급제동 pitch/roll이 max_tilt=.02를 초과했는지는 원본 Ego/AEB 상태가 없어 아직 추정이다. AEB 한계를 완화하지 않고 읽기 전용 분석기를 준비했다.

```bash
bash scripts/run_aeb_attitude_audit.sh --bag /원본/해당_실행_bag폴더
```

SQLite db3 또는 설치된 mcap 플러그인으로 모델 거부 tick의 Ego quaternion/yaw와 AEB 상태를 짝지어 TILT_ONLY/YAW_ONLY/둘 다/한계 내/미기록으로 분류한다. 기본 비교 한계는 실제 시험 프로필의 tilt .02/yaw .05다. `AEB_ATTITUDE_AUDIT_COMPLETE`는 기록 분석 완료이며 제동 성능 PASS가 아니다. summary/index를 전달하면 발표 설명을 근거로 갱신한다.
