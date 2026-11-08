# P0: Supervisor 시작 단계와 Risk 미세 음수 속도 — 검토용 명세

2026-11-08 KST. 공동 합의서·기본 ROS 노드에 적용하지 않은 후보 명세다. 별도 opt-in ROS 시험 모듈을 추가했다. 새 리허설 댓글 1·6번의 11/10 오전 기한에 맞춰 준비한다.

## 기존 코어에서 재현한 점

- Supervisor는 첫 틱 risk가 0.8초 기한 안에 오지 않으면 INPUT_MISSING:risk를 latch한다. 다음 틱 입력이 정상이어도 기존 리셋 조건을 만족하기 전까지 목표 속도 0이 유지된다.
- RiskCoordinator는 유한한 음수 ego_speed도 INVALID_EGO로 거부한다. −0.0001m/s 입력으로 이 거부를 재현했다. 속도 정규화 뒤에도 입력/문맥이 없으면 ZONE_NOT_CURRENT로 보류하며 정상 READY로 만들지 않는다.
- INVALID_EGO는 ego_s가 음수일 때도 발생한다. 브리지의 경로 양 끝 연장으로 생기는 음수 route_s 문제와 미세 음수 speed를 구분한다. route_s를 0으로 덮어써 숨기지 않는다.

## 시작 단계 후보

| 조건 | 결과 |
|---|---|
| 첫 Ego 전 | 시작 제한 시간 미개시. Ego 없는 정상 목표를 만들어 내지 않음 |
| 첫 Ego 후 필수 입력 준비 중, 정지 상태 | 목표 0, emergency=false, STARTUP_WAIT_INPUTS. 단순 미수신/준비 대기만 latch 유예 |
| 같은 tick의 필수 요청과 정상 health, 시효가 유효한 3개 연속 tick | 시작 완료. 완료 tick과 그 중복 콜백은 계속 목표 0, 다음 새 tick부터 기존 정상 규칙 사용 |
| 누락된 tick, 준비가 끝나지 않은 중간 tick, stale 입력 | 준비 연속 수를 채울 수 없음. 중복 tick을 여러 번 세지 않음 |
| 시작 후 5초 초과(경계 포함) | STARTUP_TIMEOUT으로 기존 MRM latch 경로에 전달 |
| estop, 명시적 sensor fault, invalid health, 실제 emergency 요청 | 시작 중에도 즉시 기존 고장/정지 경로. 단순 입력 준비 대기로 위장하지 않음 |
| 움직이는 상태에서 시작 | 시작 유예로 입력 고장을 가리지 않도록 STARTUP_MOVING 정지 처리 후보 |
| 시작 완료 후 입력 누락 | 기존 0.8초 응답 기한·emergency/latch 규칙 유지. 시작 유예로 자동 재진입하지 않음 |
| tick/stamp 역행 또는 다른 tick의 정지된 stamp | 새 시작으로 간주하지 않고 세션/시각 오류 처리 |

5초는 **steady 실시간**으로 정하는 안이다. 댓글의 100틱은 20Hz에서의 설명값으로 보고 별도 동등 조건으로 취급하지 않는다. bag 0.25배속에서는 100틱이 20초이므로 이 정의를 답변에서 명시한다. 시뮬레이션 clock이 멈춰도 steady timer에서 종료돼야 한다.

시작 단계는 내부 상태/진단 reason으로 표현한다. DrivingMode 메시지에 새 enum을 임의로 추가하지 않는다. estop은 최대 제동, sensor_fault는 기존의 제한 감속 MRM 구분을 유지한다. 정상 요청의 emergency를 시작 유예로 가리지 않는다.

### ROS 연결에서 반드시 검증할 것

1. 첫 Ego에서 목표 0을 내더라도 그 tick의 늦게 도착한 risk/health를 완료 증거로 집계할 수 있어야 한다. 기존 drain이 tick을 바로 삭제하는 곳에 조건 하나만 추가하면 준비가 영원히 끝나지 않을 수 있다.
2. 한 tick에 중복 콜백/타이머가 있어도 준비 횟수나 응답 기한을 갱신하지 않는다. 같은 tick에 출발 목표와 정지 목표를 번갈아 발행하지 않는다.
3. proposed는 zone+risk+health, aeb는 zone+aeb_baseline+health, fixed_slow는 zone+health를 사용한다. age·stamp·세션과 정상 health를 실제 입력에서 확인한다. 요청만 받아 놓고 시효 검사를 생략하지 않는다.
4. timeout·estop·sensor fault 뒤에는 기존 실제 정지/정상 입력/운영자 reset 조건을 유지한다. 후보 모델의 FAILED가 자동으로 풀리지 않는 점을 실제 reset 수명주기와 연결한다. 별도 시험 모듈에서 실제 ROS 메시지로 이 수명주기를 검증한다.
5. 시작 중 Ego 중단·clock 중단, 같은 tick의 늦은 입력, 중복/순서 역전, 시작 완료 직후 입력 고장, F1에서 MRM/MRC를 합성 ROS로 확인한 뒤 적용한다.

## Risk 속도 정규화 후보

| 원본 속도 | 판단용 값 | 처리 |
|---|---:|---|
| −0.05 ≤ v < 0 m/s | 0 | 미세 정지 오차로 정규화하고 원값/정규화 여부를 진단에 보존 |
| v ≥ 0, 유한 값 | 원값 | 변경 없음 |
| v < −0.05, NaN/Inf, 잘못된 자료형 | 정상 값 생성 안 함 | 기존 유효하지 않은 Ego 처리 |

관측용 원본 메시지와 bag은 바꾸지 않는다. Risk의 정상 경로와 만료/문맥 불완전 경로가 같은 정규화 규칙을 사용하도록 연결한다. 이 수정으로 새 context가 생기는 것은 아니며 위치·도로 문맥·건강 입력 검사를 그대로 유지한다.

## 준비물의 검증 범위

분리된 `p0_candidate_spec.py`와 `check_p0_preparation.py`의 32개 검사가 통과했다. 현재 고장 재현, 준비 3틱/중복/누락, steady 5초 경계·정지 clock, estop·sensor fault, 세 방식의 운용 중 timeout 유지, 미세 음수 경계와 실제 역주행/비유한 값 거부, 문맥 보류 유지, 기존 소스 보존을 확인했다.

위 32개는 초기 코어 후보 명세 검사 기록이다. 이후 실제 ROS 시험 모듈 `supervisor_startup_trial.py`, `risk_speed_trial.py`와 분리 실행 검사를 추가했다. 최신 ROS 결과와 노트북 실행법은 [오늘 실행 순서](../plans/2026-11-08-execution.md) 및 [ROS 검증 기록](../results/integration_p0_ros_2026-11-08.json)을 참조한다. 기본 supervisor/risk/msg/YAML과 합의서는 그대로다. CARLA 통합·폐루프는 후속 검증이다.
