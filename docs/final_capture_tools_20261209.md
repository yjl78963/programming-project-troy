# 최종 CARLA 수집 및 평가 도구

실제 주행은 김재원 연구실 PC에서 실행한다. 이용재 컴퓨터에서는 코드·합성 ROS bag·기존 원본을 이용한 추출 검증만 수행한다. 연구실 요청과 설치 명령은 [김재원 요청서](handoffs/2026-12-09-jaewon-final-capture.md)에 있다.

## 사용

~~~bash
python -B scripts/run_final_carla_validation.py --case s3_latest \
  --carla-root /실제/CARLA_0.9.15 --output ~/pp_final_runs/s3_latest_01 --plan
python -B scripts/run_final_carla_validation.py --case s3_latest \
  --carla-root /실제/CARLA_0.9.15 --output ~/pp_final_runs/s3_latest_01 --video
python -B scripts/evaluate_final_carla_capture.py \
  --capture ~/pp_final_runs/s3_latest_01 --output ~/pp_final_runs/s3_latest_01/review_02 --video
~~~

출력 폴더가 이미 있으면 덮어쓰지 않는다. custom은 --scenario를 요구한다. --method proposed/aeb/fixed_slow를 선택하며 세 방식은 별도 실제 주행으로 수집한다. --profile baseline/latest는 미리보기·허용 오차·제어 taper의 선택이다. s3_baseline은 가림 없는 주행 기준이 아니다.

--half, --realtime-rate, --creep-speed, --recovery-ticks, --lane-width, --left-lanes, --right-lanes는 실행별로 명시할 수 있다. 기본값은 false, 0.1, 1.0, 1, 3.5, 1, 0이다. 시작 후 실제 노드의 파라미터와 C3 모델 해시를 확인한다.

## 기록과 평가의 의미

TROY_EVALUATION_CAPTURE_DIR와 TROY_EVALUATION_RUN_ID가 설정된 실행에만 브리지 계측을 활성화한다. 수집기가 이 환경 변수를 자식 프로세스에 전달한다. 일반 launch의 판단 정책과 기본값은 바꾸지 않는다.

bridge_evaluation.jsonl은 브리지의 같은 snapshot.frame/ROS stamp에 대응하는 실제 CARLA bounding_box 모서리, 전면 face, ego 물리·날씨, 같은 PID의 time.monotonic_ns 시작·종료를 기록한다. 실제 ego 역할명은 ego_vehicle이다. 평가용 GT는 제어 이후 파일에만 기록하며 판단 입력으로 전달하지 않는다.

처리 구간 이름은 after_world_tick_before_sensor_wait_to_after_control_apply다. world.tick 반환 직후부터 센서 대기·센서 발행·검출/판단 및 DDS 응답 대기·제어 적용까지의 경과시간이다. world.tick 실행, 평가 파일 IO, spectator 갱신과 배속 pacing은 제외한다. CPU 사용시간이나 개별 노드의 순수 계산시간이 아니다. bridge_cycle_mean_ms와 p95는 이 정의로만 해석한다. 계측 파일 IO가 실제 실행 처리량에 미치는 영향은 연구실에서 별도로 확인한다.

전면 여유는 실제 차량 전면 bounding-box face와 보행자 bounding-box 외곽을 world XY에 투영한 다각형/선분 사이 최단거리다. 상자의 local location/rotation과 actor transform을 적용하며 중심 거리에서 차량 길이를 빼지 않는다. 겹침은 0이며, CARLA 충돌 센서 이벤트를 대체하지 않는다. 모든 보행자를 대상으로 보수적인 최솟값을 쓴다. 메시 형상·동적 보행 애니메이션의 피부 외곽을 정밀 측정하는 값은 아니다.

정지 구간은 |speed|≤0.1m/s가 0.5초 이상 이어진 구간이다. 구간 안 형상 자료가 하나라도 없으면 정지 여유는 null이다. 사람이 없는 장면의 정지 여유도 null이다. 처리시간도 대상 틱 하나라도 영수증이 없으면 집계값은 null이다.

route_finished가 없으면 traversal_time_s는 null이다. school_observed_duration_s는 스쿨존 안의 처음/마지막 관측 틱 사이 시간이며 마지막 경계 밖까지 관측됐을 때만 제공한다. 경계 교차를 보간한 정확한 통과시간 또는 +20% 목표 판정값은 아니다. max_deceleration_mps2는 기록된 전체 감속의 최대값이며 계획 감속 구간만 분리한 값은 아니다. stop_intervals와 모든 collision 이벤트를 함께 남겨 정지 이후 접촉을 확인한다.

S7은 두 번째 pedestrian_trigger를 실제로 기록해야 한다. 첫 정지·재출발만으로 두 아이 대응을 완료 처리하지 않는다. F1은 /sim/fault, /system/health, /system/mode와 원본 시각을 함께 확인한다.

도구는 scenario_passed와 collision_log_complete를 자동 true로 만들지 않는다. 수집 종료 코드 0은 자료 수집 완료이며 시나리오 합격이 아니다. 물리·날씨·버전·입력·반복 조건의 비교와 최종 통과 판정은 실제 실행 검토 뒤 수행한다.

## 영상

원본 rgb8/bgr8/rgba8/bgra8과 행 padding을 처리한다. 20fps 시뮬레이션 시간으로 저장하고 각 출력 프레임의 원본 stamp를 camera.frames.json에 연결한다. 의도적 F1 중단과 기록 누락 구간에는 missing_camera_placeholder 검은 프레임을 넣는다. 해당 stamp는 표시용 격자 시각이며 기록된 카메라 표본이 아니다. codec 미지원 등은 video_error로 보고한다. 영상에는 아직 검출 박스·판단 사유 오버레이를 넣지 않는다.

## 로컬 검증과 남은 실제 확인

~~~bash
source /opt/ros/humble/setup.bash
source install/setup.bash
PYTHONDONTWRITEBYTECODE=1 /usr/bin/python3 -B scripts/test_final_carla_capture.py
~~~

합성 검사와 기존 11월 원본 추출은 CARLA 재주행이 아니다. 실제 RPC 형상 기록·파라미터 적용·recorder flush·새 주행 성능은 김재원 실행으로 확인해야 한다. 과거 원본에 없는 형상·전체 처리시간을 이번 코드로 복원했다고 간주하지 않는다.
