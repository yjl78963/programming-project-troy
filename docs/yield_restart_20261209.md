# S2 양보 해제 및 S7 재출발 대응

3순위 S3 완료 판정은 사용자 요청으로 보류했다. 4순위인 S2 양보 해제·재출발과 S7 두 번째 보행자 대응의 로컬 구현 및 검증을 진행했다. 실제 CARLA 실행은 김재원 담당이다.

## 수정한 동작

기존의 “관측으로 확인한 반대편 또는 자차 뒤 위치가 시뮬레이션 시간1초 동안 유지될 때 해제” 원칙을 유지한다. 예측 위치·보류 시간 만료로 보행자를 지우지 않는다.

- 한 번만 순회할 수 있는 관측 iterable을 두 번 소비해 마지막 확인 위치가 사라지던 문제를 수정했다.
- 역행한 tick·잘못된 tick 이후 해제 누적을 초기화하고 잘못된 tick 형식은 예외 대신 invalid 결과로 처리한다.
- 중간 변환 실패 iterable을 빈 관측으로 바꾸지 않는다. 잘못된 시각 이후 다음 정상 시각에서 이전 값을 빼다 실패하는 경계도 보완했다.
- 경로 문맥 무효화 시 이전 해제 진단을 지운다.
- 첫 ID가 해제되는 틱에 다른 ID가 보이면 그 ID의 양보를 유지하고, 남은 실제 관측에 맞는 이유를 남긴다.
- /planning/risk_status에 held_track_ids와 release_evidence를 추가했다. 근거는 OBSERVED_OPPOSITE_SIDE, OBSERVED_BEHIND_EGO, NO_POSITIVE_CLEARANCE와 elapsed_ns/released다.

실제 재출발 목표는 Risk·Zone·Supervisor의 기존 속도 제한과 중재를 거친다. 보행자 양보가 풀려도 가림 상한은 계속 적용한다. MRM/MRC latch 해제 정책은 변경하지 않았다.

## 로컬 검증

- 양보/보행자/위험 통합/크리프 코어86개.
- 기록된 단계 평가8개.
- 수집·직렬화·영상 회귀18개. RiskState 결정·critical_track_id와 SpeedRequest 사유가 CSV에 남는지 확인.
- 실제 Risk/Zone/Health/Supervisor ROS 연결3건: 첫 정지→1초 확인 후 해제→주어진 실제 속도0.3에서 재출발→두 번째 ID 정지→다시 해제, 첫 ID 해제와 두 번째 ID 동시 관측, 센서 fault latch 이후 양보가 풀려도 목표0 유지.

ROS 검사에는 합성 센서·객체·ego 속도를 공급했다. 차량 운동·검출기 정확도·CARLA 충돌 회피를 검증한 결과가 아니다. 원본 S2/S7 주행의 실제 재출발 완료 판정은 김재원 실행 후 수행한다.

## S7 트리거의 별도 문제

공식 scenarios/s7_consecutive.yaml의 두 번째 아이는 앞 아이가 횡단 완료했고, ego가 횡단선 앞에 있으며 실제 속도가1m/s 이상일 때 출발한다. 현재 크리프 목표1m/s와 제어 taper의 실제 약0.76m/s가 결합되면 이 트리거가 성립하지 않을 수 있다. scenario.py의 실제 update 함수에 합성 actor를 넣어0.76에서는 미출발,1.0에서는 출발함을 확인했다.

공식 YAML은 바꾸지 않았다. 비교·검토용 scenarios/s7_consecutive_creep_restart_trial.yaml을 별도로 준비했다. 두 번째 아이의 min_ego_speed만0.2m/s로 낮추고 variant를 명시했다. 첫 횡단 완료·양의 횡단선 gap·동일 출현 위치·3틱 settle 조건은 유지한다. 이 별도 조건은 공식1m/s S7의 결과로 섞지 않고 김재원과 검토 후 채택 여부를 결정한다.

## 실제 기록 평가

새 수집 CSV는 Risk 결정, critical_track_id, perception tracking IDs와 해제 근거를 보존한다. CARLA actor_id와 perception track_id는 서로 다른 ID이며 같은 숫자라고 가정하지 않는다.

~~~bash
python -B scripts/evaluate_final_carla_capture.py \
  --capture /받은/실행폴더 --output /받은/실행폴더/review_s2_s7

python -B scripts/analyze_yield_sequence.py \
  --capture /받은/실행폴더 --evaluation /받은/실행폴더/review_s2_s7 \
  --output /새/출력/sequence.json
~~~

분석기는 원본 scenario와 실행ID·CSV/이벤트 해시를 확인한다. S2는1명, S7은서로 다른 actor의2회 trigger와 각 정지·양보 결정·1초 긍정 근거·실제 재출발을 확인한다. S7의 재출발 속도는 수집한 시나리오의 min_ego_speed를 사용한다. 공식1m/s 조건에0.3m/s 재출발을 넣으면 충족으로 처리하지 않는다.

MRM/MRC 정지·목표0만으로 보행자 양보 성공을 판정하지 않는다. 두 번째 아이 미출현, 해제 근거/모드 누락과 미완주는 단계 성공으로 처리하지 않는다. sequence_observed는 관측된 단계 확인이며 collision_log_complete와 scenario_passed는 별도 실제 검토 전 null이다.

## 다음 실제 시험

S2 8m부터 첫 정지·해제 근거·재출발을 확인하고4.5/14m로 확장한다. 마지막 확인 위치가 경로 안에 남아 양보가 유지되면 원본 객체·센서·추적 품질로 원인을 분석하며 타이머 만료로 강제 해제하지 않는다.

S7은 공식1m/s 조건의 두 번째 trigger 유무를 먼저 기록한다. 별도0.2m/s 시험은 다른 출력 폴더와 동일 조건의 비교 방식으로 실행한다. 첫 아이 횡단 후 재출발·두 번째 trigger·재제동·재출발·완주를 끝까지 녹화하고 정지 이후 충돌 이벤트도 관찰한다.

김재원용 실행 요청은 handoffs/2026-12-09-jaewon-s2-s7.md, 검증 기록은 ../results/yield_restart_20261209/validation.json과 ros_final.json에 있다.
