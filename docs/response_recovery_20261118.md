# 반복 응답 누락 회복 예산

11/10 요청 D의 기본안(정상 응답5틱 후 누락 카운터 초기화)을 별도 설정으로 구현했다. `response_grace:=true response_grace_recovery_ticks:=5`로 선택한다. 기본값1은 이전 동작을 유지한다. 정책은 실행 중 변경할 수 없다.

누락된 틱은 항상 목표0/emergency이며, 정상 응답은 즉시 원래 판단을 따른다. 정상 응답5틱 전까지 누락 횟수를 보존한다. 새 누락이 오면 정상 연속 횟수는0이 되고, 누락 누계11번째에서 latch된다. 중복·지연된 같은 틱 응답으로 예산을 초기화할 수 없다. 틱 누락·역순·비정상 시간 간격은 latch된다. 연속 누락 구간별0.5초 한계도 유지한다. 정상 복귀 중 시간은 새 누락 구간의 시간이 아니며, 누락 틱의 누계는5틱 회복까지 유지한다. 이 시간 해석은 정책 구현 선택이며 실제 연구실 주행으로 확인해야 한다.

`/system/supervisor_response_grace`에는 missing_count, healthy_count, recovery_ticks, elapsed_sim_ns를 남긴다. healthy_count가5가 되기 전에는 `RESPONSE_RECOVERING`으로 회복 중임을 표시한다. 정상 판단이 긴급정지를 요구하면 그 정지는 그대로 유지된다. 센서 이상·estop·잘못된 입력은 기존의 즉시 latch 경로를 따른다.

검증: 기존 ResponseGrace16건 + 신규7건, 정상5틱 정책의 실제 Supervisor ROS16건(proposed/AEB 각8건), 기존 기본 정책 ROS20건, launch9건 통과. 합성 입력을 이용했으며 충돌 뒤 동작 또는 실제 차량 안전을 검증한 것은 아니다. 실제 누락 원본과 CARLA 재시험이 남았다.
