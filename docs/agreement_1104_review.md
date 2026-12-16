# 11/4 추가 합의 검토와 Supervisor 개발 범위

> 당시 개발 단계의 기록입니다. 현재 공동 원본은 [interface_agreement.md](./interface_agreement.md), 현재 재현 절차는 [prototype_checkpoint.md](./prototype_checkpoint.md)를 따릅니다.

기준: 사용자가 제공한 인터페이스_합의서_1104.docx.
판정: Supervisor 최소 구현을 시작하기 위한 필수 추가 합의는 없음.
이 문서와 최신 합의서의 확정 사항은 이전 interfaces.md 검토 초안의 제안보다 우선한다.

## 확정 사항

- HealthMonitor·AEB baseline: 이용재. 표·그림·패키지 설명에 반영됨.
- 입력은 stamp가 아닌 tick 필드로 매칭. 출력 헤더는 기준 EgoState에서 복사.
- proposed: zone + risk + health.
- aeb: zone + aeb_baseline + health.
- fixed_slow: zone + health, 고정 속도는 파라미터.
- 정상 선택: 최소 속도와 emergency 논리합.
- 전체 응답 마감: ego 수신 후 실제 시간 0.8초, 개발용 잠정값.
- 필수 입력 누락·마감 초과: 0m/s, emergency=true.
- 명시적 센서 고장(F1/F3): 0m/s, emergency=false, MRM.
- 센서 고장 때문에 risk 요청이 없는 경우를 최대 제동 누락 오류로 재분류하지 않음.
- estop=true: 최대 제동과 MRM.
- 실제 정지 후 MRC. 복구/estop=false만으로 출발하지 않음.
- 리셋은 estop 해제·필수 입력 정상·실제 정지에서 /system/reset(Empty) 수신 시 허용.
- /planning/risk, ZoneInfo.occlusions 사용. 별도 OcclusionArray를 만들지 않음.

## 이번 단계

src/pp_planning/pp_planning/supervisor_core.py와 전용 단위 검사를 추가한다.
Python 내부 자료구조로 틱별 속도 선택·대기·실패 분류를 검증한다.
이 자료구조는 새 ROS 메시지가 아니며 pp_msgs를 변경하지 않는다.
0.8초는 함수에 입력하는 테스트 값으로 확인하며 실제 타이머 성능 측정은 아니다.

MRM/MRC 상태 유지·정지 시간 판정·리셋 수신·ROS 토픽·steady 타이머는 다음 단계다.
현재 코어만으로 실제 차량이나 CARLA를 제어하지 않는다.
누락 health/불완전 health/ego 고장은 명시적 카메라·LiDAR 고장과 구분한다.

## 이후 확인

v_stop/t_hold는 시험 파라미터로 조정한다.
센서 기반 가림 2단계의 차량 형상 전달·횡단보도 입력 계약은 해당 기능 전에 보완한다.
문서 말미의 초안/체크박스 표시는 본문 확정 사항에 맞춰 정리하면 된다.
