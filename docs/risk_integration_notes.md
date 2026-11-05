# D5-3 Risk 판단 통합과 입력 부족 처리

노트북에서 D5-2 보행자 코어 140개 통과를 확인한 다음 단계다.
이번 구현은 Python 통합 코어이며 ROS 노드·공유 메시지를 변경하지 않는다.

## 입력 계약

Frame(tick, data, fresh)는 호출자가 같은 틱과 신선도를 확인한 내부 묶음이다.
zone.data는 ZoneData(제한속도 m/s, Candidate 배열, rear_coverage m)다.
objects.data는 Pedestrian 배열이다. 성공한 빈 배열과 Frame 미수신을 구분한다.
rules.data는 필수 정지 규칙의 현재 결과: True=정지 필요, False=정지 필요 없음, None=미확인.
False는 기본값으로 추정하지 않고 실제 문맥으로 확인해야 한다.
선택 입력 sensor.data=True는 같은 틱 HealthMonitor가 확인한 센서 저하 근거다.
객체 미수신만 보고 센서 저하로 바꾸지 않는다.
fresh=True는 단순 수신 표시가 아니다. ROS 어댑터가 시각·데이터 품질을 검증해야 한다.

## 결합 규칙

유효한 가림·보행자·구간 속도 중 최솟값을 취한다. 긴급제동은 논리합이다.
필수 정지 규칙 True이면 0m/s이며 다른 위험의 긴급제동을 가리지 않는다.
입력 누락·틱 불일치·오래된 입력·미확인 규칙은 request_ready=false다.
이 결과를 정상 risk 요청으로 발행하지 않고 Supervisor 응답 마감 정지에 연결한다.
같은 틱의 명시적 센서 저하와 유효한 지도/규칙에서는 정지 요청만 허용한다.
이때 inputs_complete=false, request_ready=true, v_allowed=0, decision=None이다.
센서 저하 중 검출이 와도 보행자 해제 근거로 세지 않는다.
inputs_complete는 요구 프레임/값 검증 상태이며 모든 물리 정보의 확보·안전 증명이 아니다.

## 후미 범위와 기억

rear_coverage는 생산자가 중심 뒤쪽 얼마까지 후보를 계산했는지 확인한 메타데이터다.
최소 rear_offset+pass_margin이 필요하며 None/부족한 범위면 정상 요청을 보류한다.
현재 ZoneInfo 메시지에는 이 필드가 없으며, 생산자 설정과 구현을 검증한 어댑터가 부여해야 한다.
현재 생산자의 중심 기준 필터는 ROS 연결 전에 후미 범위로 보완해야 한다.
기억만으로는 Risk가 늦게 시작한 경우의 누락을 복구할 수 없기 때문이다.
확인한 후보는 중심 통과·빈 배열만으로 지우지 않고 후미+여유가 지난 뒤 제거한다.
같은 ID/시작/끝 구간의 cleared=true만 해당 기억을 직접 해제한다.
측면 간격 증가만으로 기존의 더 보수적인 간격을 완화하지 않는다.
같은 장애물 ID의 떨어진 구간은 따로 보존한다. 기본 캐시 256개 초과는 정상 출력 보류다.
새 세션은 관련 노드와 통합 코어를 함께 초기화한다. 과거 틱으로 자동 초기화하지 않는다.

## RiskState 표현

기존 enum으로 정확히 표현 가능한 경우에만 decision에 FREE/OCCLUSION_STOPPABLE/PEDESTRIAN_YIELD를 넣는다.
입력 불명, 규칙 정지, 정지 가능 범위 초과 등은 decision=None으로 표시할 수 있다.
None을 RiskState.FREE(0)로 바꾸지 않는다. request_ready와 decision을 각각 확인해야 한다.
규칙 정지는 정지 요청이 준비돼도 기존 RiskState에 전용 enum이 없어 상태는 미지정이다.
critical_obstacle_id는 지도 ID, critical_track_id는 추적 객체 ID로 구분한다.
통로 진입시간은 충돌 TTC가 아니므로 min_ttc에 복사하지 않는다.
FREE는 제공된 모델/문맥 안의 알려진 제한이 없다는 뜻이며 실제 도로 안전 증명이 아니다.

## ROS 연결 전에 확인할 항목

1. 차도 가장자리·횡단보도·정지선 및 일시정지 상태의 입력 출처/담당/형식.
2. 가림 생산자의 후미 범위와 같은 세션/좌표계의 객체 경로 투영·신뢰성 판정.
3. UNKNOWN/규칙 정지/범위 초과의 상태 표시 방식. 기존 enum을 임의로 변경하지 않는다.
4. 실제 시야 확보 해제, 영구 소실 추적의 운영자 복구, 선통과 속도 하한 보장.
현재의 검사용 문맥·치수·제동값을 실측/팀 합의 완료로 기록하지 않는다.

## 실행

bash scripts/check_risk_integration.sh: 기존 140개 + 새 20개 = 총 160개 검사.
성공 표시 RISK_INTEGRATION_CHECK_PASS. 로그 ~/pp_notes/day5/risk_integration.*.log.
실제 Risk ROS 발행·보행자 인지·횡단보도 법규 상태 계산·CARLA 제동 시험은 아직 범위 밖이다.
