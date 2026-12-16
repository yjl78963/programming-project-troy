# D9-2 AEB ROS 연동 — 2026-11-05

## 단계와 검증 범위

- D9-1: 사용자 노트북 출력에서 AEB 코어 25개 검사 및 AEB_CORE_CHECK_PASS 확인.
- D9-2: AEB ROS 노드와 실제 Supervisor의 합성 입력 연동 검사 준비.
- CARLA/실제 센서/실제 제동 성능은 검증하지 않았다. 비교 실험의 우열도 아직 미확인이다.

## 실행 위치

터미널 A는 창 이름이다. 작업 폴더는 `~/programming-project-troy`이다(끝에 s 없음).
코드는 `src/`, 검사는 `scripts/`, 문서는 `docs/`에 생성한다.
임시 설치 스크립트는 `/tmp`, 로그·결과는 `~/pp_notes/day9`에 저장한다.
생성기는 내부에서도 저장소로 이동한다. 클라우드의 파일이 노트북에 자동 복사되지는 않는다.

## 인터페이스와 잠정 모델

- 입력: `/ego/state` EgoState, `/perception/objects` ObjectArray,
  `/planning/zone_info` ZoneInfo. 셋 모두 같은 tick, 같은 stamp, frame_id=map.
- 출력: `/planning/speed_requests` SpeedRequest(source=aeb_baseline),
  `/planning/aeb_status` diagnostic_msgs/DiagnosticArray. 요청은 입력 ego의 header와 tick 복사.
- map 위치를 ego의 yaw로 base_link에 변환한다. map 절대 객체 속도에서 ego의 전진 속도를 뺀다.
  위치 m, 속도 m/s, TTC s, yaw/yaw_rate rad 및 rad/s.
- 고정 방향·평면·등속 근사이다. yaw_rate 0.01 rad/s 초과, roll/pitch 0.02 rad 초과,
  높이 차이 0.5m 초과는 이 단계에서 정상 주행 요청을 내지 않는다.
  임계값과 차체 치수는 모두 합성 시험용 잠정값이며 실제 차량에 맞춘 합의/보정이 필요하다.
- 보행자만 AEB 대상이다. 현재 객체 목록의 age>=2, num_points>=3, confidence>=0.5를 요구한다.
  Object.msg에 관측 여부 필드가 없으므로 발행자가 현재 관측 객체만 발행한다는 기존 계약에 의존한다.
  외부 추적기가 예측 객체를 섞어 보내면 별도 관측 플래그/메시지 합의가 필요하다.
- 확인된 긴급 보행자가 있으면 다른 보행자가 불확실해도 0m/s/emergency=true를 요청한다.
  그 외 불확실한 입력은 요청을 보류한다. 받은 빈 배열은 제한속도 요청을 내며 미수신과 구분한다.
- AEB 응답 기한은 첫 ego 수신 후 steady clock 0.6s, Supervisor 기한은 기존 0.8s이다.
  중복은 기한을 연장하지 않는다. 누락/오류로 AEB 요청이 없으면 aeb 모드 Supervisor가 정지 상태를 유지한다.
  세션 시간/tick 되감기는 캐시를 지우며 새 세션의 ego를 먼저 받은 뒤 입력을 다시 보내야 한다.
- Supervisor method=aeb: zone+aeb_baseline+health 사용; method=proposed: zone+risk+health 사용.
  확인된 정상 AEB 긴급 요청 자체는 기존 Supervisor에서 MRM 래치가 아니다.
  입력 누락에 따른 MRM/MRC는 복구만으로 해제되지 않고 정지 후 reset이 필요하다.
- health와 zone 입력은 검사에서 합성한다. 전체 센서 파이프라인 검사와 구분한다.
- setup.py/package.xml에 실행 항목/의존성이 추가된다. 기존 bag 버전 고정 검사는
  소스 버전 불일치를 보고할 수 있다. 과거 bag을 수정하지 말고 새 기준 기록 여부를 별도로 판단한다.

## 노트북 실행

다른 시험 노드는 각 터미널에서 Ctrl+C로 종료한다. 검사 스크립트가 domain 91/localhost를 설정하고
AEB와 Supervisor를 직접 시작하고 정리하므로 터미널 B/C에서 별도 노드를 띄우지 않는다.

```bash
source /opt/ros/humble/setup.bash
cd ~/programming-project-troy
colcon build --symlink-install --packages-up-to pp_safety pp_planning pp_bringup --parallel-workers 2
source install/setup.bash
ros2 pkg executables pp_safety
bash scripts/check_aeb_ros.sh
```

정상 종료: 18개 PASS, RESULT_DIR, AEB_ROS_CHECK_PASS, 검사 로그 경로.
실패하면 최초 FAIL 또는 traceback부터 마지막까지와 로그 경로를 공유한다.
코드 수정 후 반드시 빌드 성공을 확인한 다음 검사를 실행한다.
