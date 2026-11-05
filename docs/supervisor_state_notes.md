# D3-2 Supervisor 상태 머신

구현 파일: src/pp_planning/pp_planning/supervisor_state.py.
검사 파일: src/pp_planning/test/test_supervisor_state.py.
기존 supervisor_core.py와 기존 검사 파일은 변경하지 않는다.

## 구현 범위

- 센서 고장: MRM, 0m/s, 일반 감속 정지 요청.
- estop·입력 오류·마감 초과: 최대 제동 정지를 유지.
- 정상 입력 복구 또는 estop=false만으로 자동 재출발하지 않음.
- 실제 관측 속도가 v_stop 이하로 t_hold 이상 유지되면 MRC.
- 관측 공백·재이동·시간 역행은 정지 유지 증거를 초기화.
- 리셋은 MRC·estop 해제·현재 정상 비긴급 입력일 때만 허용.
- 거부한 리셋은 나중에 자동 적용하지 않음.
- 허용한 리셋의 현재 시각에는 0m/s를 유지하고 다음 틱에 정상 요청 적용.
- 정상 AEB 요청의 emergency와 운영자 estop에 의한 상태 고정을 구분.

## 시험 파라미터와 한계

검사값: v_stop=0.1m/s, t_hold=0.5s, max_sample_gap=0.25s.
실제 차량에서 확정된 값이 아닌 가상 시간 단위 검사용 값이다.
실제 연결에서는 센서 주기와 시험 결과에 맞춰 YAML 파라미터로 제공한다.
max_sample_gap은 긴 관측 공백을 계속 정지한 시간으로 오인하지 않도록 한다.
상태 머신의 sim_time은 EgoState.header.stamp 기준이다.
응답 마감 0.8초를 재는 steady clock과 별개다.
현재 틱의 새 코어 판단만 전달하는 것은 다음 ROS 연결 계층의 책임이다.

검사 범위: 기존 코어 20개 + 상태 머신 20개, 총 40개.
ROS 토픽·타이머·실제 정지 성능은 이번 단계에서 검증하지 않는다.
노트북 검사 성공 후 D3-2 완료로 기록한다.
