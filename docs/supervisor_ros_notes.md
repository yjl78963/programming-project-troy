# D3-3 Supervisor ROS 연결

## 연결

입력: /ego/state, /planning/speed_requests, /system/health,
/planning/zone_info, /system/estop, /system/reset.
출력: /control/target_speed, /system/mode.

- 11/4 합의대로 tick으로 결합하고 출력 헤더는 EgoState에서 복사한다.
- 일반 주기 출력은 입력 순서대로 틱당 한 번 확정한다.
- 운영자 estop/reset과 늦게 보고된 명시적 고장은 추가 정지·상태 이벤트를 낼 수 있다.
- steady-clock 타이머로 /clock이 멈춰도 0.8초 개발용 마감을 처리한다.
- 필수 센서 이름은 camera_front/lidar_top이며 항목 누락은 잘못된 health로 처리한다.
- 시작 파라미터를 바꾸려면 노드를 재시작한다.
- v_stop/t_hold/max_sample_gap/fixed_speed는 아직 개발용 설정이다.
- 짧은 estop 신호도 유지하며 false만으로 해제하지 않는다.
- 리셋은 현재 입력의 신선도를 검사하고 거부한 요청을 보관하지 않는다.
- 큐·캐시는 제한한다. 같은 ego 재전송으로 마감이 연장되지 않는다.
- 틱/시각 되감기는 캐시를 지우고 정지한다. 자동 재출발하지 않는다.

## 검증 범위

통신 검사는 별도 로컬 도메인에서 가짜 요청과 health를 발행한다.
/clock이 없는 use_sim_time=true 환경에서도 마감이 동작하는지 확인한다.
이 검사는 HealthMonitor 구현이나 실제 센서 정상 여부를 검증하는 것이 아니다.
CARLA 제어·실제 제동 성능·전체 처리 시간 목표는 아직 검증하지 않았다.
현재 노드는 ego 틱을 받은 뒤 해당 틱을 대상으로 명령을 발행한다.
ego/브리지 통신 자체가 중단된 경우 마지막 틱 정지 이벤트만으로 실제 제동을 보장할 수 없다.

## 단독 실행

빌드와 source 후 저장소 루트에서:

```bash
ros2 run pp_planning supervisor --ros-args --params-file src/pp_bringup/config/supervisor.yaml
```

입력이 없으면 waiting for /ego/state 상태로 대기하는 것이 정상이다.
실제 연결 전에 기존 stub을 종료하고 최종 목표 속도 발행자를 하나로 둔다.
합성 검사는 실제 CARLA와 다른 ROS 도메인에서만 실행한다.
