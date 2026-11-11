# 11/12 중간발표 노트

## 1
프로그래밍 프로젝트 중간 발표
권장 시간 8초 / 본문 600초 구성
안녕하세요. 김재원·이용재 팀입니다. 가림 보행자에 대비하는 저속 자율주행의 계획 변경과 현재 구현·검증 결과를 발표하겠습니다.

근거:
E01: 초기 계획발표 · 2026.10.08
original/계획발표_김재원_이용재.pptx
E05: 최신 실제 bag 재생 결과
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/results/zone_deadline_stopped_hold_20261111/README.md

## 2
핵심 실적: 주행 결과와 수정 검증
권장 시간 20초 / 본문 600초 구성
최신 CARLA 재시험에서 세 출발 타이밍의 제안 방식은 모두 충돌 없이 양보 정지했고, 보행자가 없는 S3도 LiDAR와 크리프로 완주했습니다. 이를 뒷받침하는 원본 재생에서는 ZoneInfo 918틱과 AEB 428틱의 응답을 확인했습니다. 조건과 버전을 붙여 수치를 설명하겠습니다.

근거:
E01: 초기 계획발표 · 2026.10.08
original/계획발표_김재원_이용재.pptx
E02: 계획변경·역할조정 · 2026.11.03
sources/PP_계획변경_역할조정.txt
E05: 최신 실제 bag 재생 결과
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/results/zone_deadline_stopped_hold_20261111/README.md
E12: 최신 전달 PR 코멘트
https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6794927966
E13: 발표 최종 요약 · ba0e315
https://github.com/yjl78963/programming-project-troy/blob/ba0e315f2337b1933dc1a2fd0bb583908721478a/docs/presentation_brief_20261112.md
E14: 최종값 갱신 · 11/11 밤
https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6797419008

## 3
프로젝트 중간 발표
권장 시간 10초 / 본문 600초 구성
순서는 과제 개요와 필요성, 변경된 목표, 역할별 프로젝트 설계, 개발 일정과 실적, 중간 결과입니다. 수치의 근거와 상세 변경 목록은 부록과 변경 대장으로 남겼습니다.

근거:
E01: 초기 계획발표 · 2026.10.08
original/계획발표_김재원_이용재.pptx
E02: 계획변경·역할조정 · 2026.11.03
sources/PP_계획변경_역할조정.txt
E05: 최신 실제 bag 재생 결과
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/results/zone_deadline_stopped_hold_20261111/README.md
E12: 최신 전달 PR 코멘트
https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6794927966
E13: 발표 최종 요약 · ba0e315
https://github.com/yjl78963/programming-project-troy/blob/ba0e315f2337b1933dc1a2fd0bb583908721478a/docs/presentation_brief_20261112.md
E14: 최종값 갱신 · 11/11 밤
https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6797419008

## 4
가림 보행자에 미리 대비하는 저속 자율주행
권장 시간 20초 / 본문 600초 구성
핵심은 보행자가 보인 뒤 제동하는 것에 더해, 주정차 차량 때문에 보이지 않는 위험에 미리 속도를 제한하는 것입니다. 스쿨존 정보는 지도 문맥으로 받고, 가림 차량 후보는 LiDAR로 만드는 비교 옵션을 구현했습니다. 센서 이상과 입력 누락의 안전 정지도 포함합니다.

근거:
E01: 초기 계획발표 · 2026.10.08
original/계획발표_김재원_이용재.pptx
E03: 현재 README · 역할·목표·범위
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/README.md
E04: 인터페이스 합의서 · 11/04 이후
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/docs/interface_agreement.md
E13: 발표 최종 요약 · ba0e315
https://github.com/yjl78963/programming-project-troy/blob/ba0e315f2337b1933dc1a2fd0bb583908721478a/docs/presentation_brief_20261112.md

## 5
왜 반응형 제동만으로는 부족한가
권장 시간 15초 / 본문 600초 구성
가림 때문에 어린이를 늦게 발견하면 정지거리가 부족할 수 있습니다. 그래서 선제 속도 제한과 반응형 AEB를 같은 조건에서 비교합니다. 실제 도로 운행 허가나 완전한 L4를 주장하는 과제가 아니라 제한 시나리오의 시뮬레이션 연구입니다.

근거:
E01: 초기 계획발표 · 2026.10.08
original/계획발표_김재원_이용재.pptx
E02: 계획변경·역할조정 · 2026.11.03
sources/PP_계획변경_역할조정.txt
E03: 현재 README · 역할·목표·범위
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/README.md

## 6
계획 대비 무엇을 바꾸었나
권장 시간 25초 / 본문 600초 구성
초기에는 사전학습 검출기와 제어기를 재사용할 계획이었습니다. 교수님 피드백 뒤에는 김재원이 CARLA 데이터로 검출기를 미세조정하고 제어기를 직접 구현했습니다. 이용재는 센서 가림 후보와 검증을 추가했고 HealthMonitor와 AEB도 맡았습니다. 필수 시나리오는 세 개에서 여섯 개로 확대했습니다.

근거:
E01: 초기 계획발표 · 2026.10.08
original/계획발표_김재원_이용재.pptx
E02: 계획변경·역할조정 · 2026.11.03
sources/PP_계획변경_역할조정.txt
E05: 최신 실제 bag 재생 결과
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/results/zone_deadline_stopped_hold_20261111/README.md
E12: 최신 전달 PR 코멘트
https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6794927966
E13: 발표 최종 요약 · ba0e315
https://github.com/yjl78963/programming-project-troy/blob/ba0e315f2337b1933dc1a2fd0bb583908721478a/docs/presentation_brief_20261112.md
E14: 최종값 갱신 · 11/11 밤
https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6797419008

## 7
잠정 목표와 현재 확인 범위를 분리
권장 시간 25초 / 본문600초 구성
발표 수치는ba0e315 최종 보고를 따릅니다. 스쿨존30 km/h 초과0틱·보고최고29.61 km/h입니다. S1 진입 결과는 구간내최고29.42 km/h입니다. S2제안 세조건 충돌없음과 중심거리5.74/5.94/6.50 m를 범퍼 여유 목표와 구분합니다. 검출83.6%와 전체지연50 ms 목표는 아직 별도 개선 대상입니다.

S1 종료 관련 질의응답: 스쿨존 진입 시 감속은 정상적으로 동작했고, 구간 내 최고 속도는 29.42 km/h였습니다. 이후 LiDAR가 경로 끝의 구조물을 통로 막힘으로 판단해 경로 종료 지점 약 1.7 m 앞에서 정지했습니다. LiDAR 버전에서는 route_finished가 기록되지 않았고, 지도 기반 버전은 끝까지 주행했습니다.

발표 수치 기준: ba0e315 / control c322bd0 + trial cb15635
https://github.com/yjl78963/programming-project-troy/blob/ba0e315/docs/presentation_brief_20261112.md
https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6797419008

## 8
역할별 시스템 구조와 데이터 흐름
권장 시간 35초 / 본문 600초 구성
파란색은 김재원, 청록색은 이용재의 구현입니다. 김재원이 CARLA와 센서·검출·제어를 맡고, 이용재가 객체 위치와 속도, 가림 구간, 위험 판단, 안전 감시와 속도 중재를 맡습니다. 모든 속도 요청은 Supervisor에서 가장 낮은 값으로 합치고, 실제 제어는 브리지 한 곳에서 적용합니다. 숨은 보행자 정답은 평가에만 씁니다.

근거:
E02: 계획변경·역할조정 · 2026.11.03
sources/PP_계획변경_역할조정.txt
E04: 인터페이스 합의서 · 11/04 이후
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/docs/interface_agreement.md
E05: 최신 실제 bag 재생 결과
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/results/zone_deadline_stopped_hold_20261111/README.md
E10: 김재원 직접 구현 제어기
https://github.com/yjl78963/programming-project-troy/blob/c322bd0/src/pp_bridge/pp_bridge/controller.py
E13: 발표 최종 요약 · ba0e315
https://github.com/yjl78963/programming-project-troy/blob/ba0e315f2337b1933dc1a2fd0bb583908721478a/docs/presentation_brief_20261112.md

## 9
김재원: 실제 장면·검출·제어·재시험
권장 시간 40초 / 본문 600초 구성
김재원은 약4,300장을 자동 라벨링해 C3를 학습했고 같은 신뢰도0.6에서 재현율69.6에서83.6퍼센트가 보고됐습니다. TensorRT FP16 추론은7.62에서2.58밀리초입니다. 제어도 직접 구현해 횡오차 RMS가0.238에서0.109미터로 줄었습니다. CARLA 통합과 실제 비교 영상도 담당했습니다.

근거:
E01: 초기 계획발표 · 2026.10.08
original/계획발표_김재원_이용재.pptx
E02: 계획변경·역할조정 · 2026.11.03
sources/PP_계획변경_역할조정.txt
E03: 현재 README · 역할·목표·범위
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/README.md
E06: fe5 실제 CARLA 재시험
https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6791751467
E08: 검출기 중간 결과·C3 처리 경로
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/docs/results/day49_c3_detection_cache_user_report.json
E10: 김재원 직접 구현 제어기
https://github.com/yjl78963/programming-project-troy/blob/c322bd0/src/pp_bridge/pp_bridge/controller.py
E13: 발표 최종 요약 · ba0e315
https://github.com/yjl78963/programming-project-troy/blob/ba0e315f2337b1933dc1a2fd0bb583908721478a/docs/presentation_brief_20261112.md

## 10
이용재 ① 거리·추적·센서 가림 후보
권장 시간 40초 / 본문 600초 구성
이용재의 첫 축은 거리·추적·센서 가림입니다. 같은 tick의 카메라, 점군, TF를 묶어 위치와 속도를 추정합니다. 첫 관측이나 모호한 깊이를 속도 0의 확정 물체 또는 물체가 없다는 뜻으로 바꾸지 않습니다. LiDAR 자차점을 제거하고 정지 차량 후보의 ID와 s 범위, 간격을 유지합니다. 오른쪽 틀에는 같은 tick의 투영과 BEV 화면을 넣을 수 있습니다.

근거:
E02: 계획변경·역할조정 · 2026.11.03
sources/PP_계획변경_역할조정.txt
E04: 인터페이스 합의서 · 11/04 이후
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/docs/interface_agreement.md
E05: 최신 실제 bag 재생 결과
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/results/zone_deadline_stopped_hold_20261111/README.md
E09: 실행 코드·파라미터
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/src/pp_planning/pp_planning/lidar_zone_trial.py
E13: 발표 최종 요약 · ba0e315
https://github.com/yjl78963/programming-project-troy/blob/ba0e315f2337b1933dc1a2fd0bb583908721478a/docs/presentation_brief_20261112.md

## 11
이용재 ② 판단·안전·분석·검증
권장 시간 40초 / 본문 600초 구성
이용재는 거리와 추적, 가림 후보뿐 아니라 Risk와 Supervisor, 이관된 HealthMonitor와 AEB를 담당합니다. 실제 기록에서 자차점 혼입, 객체 미확인, 발행 마감, 정지 후 응답 누락을 분리해 수정했습니다. 원본 재생의 새 출력과 같은 커밋 CARLA 재시험 보고를 연결했고, S1 종단과 재출발 같은 후속 문제는 남겨 두었습니다.

근거:
E02: 계획변경·역할조정 · 2026.11.03
sources/PP_계획변경_역할조정.txt
E04: 인터페이스 합의서 · 11/04 이후
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/docs/interface_agreement.md
E05: 최신 실제 bag 재생 결과
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/results/zone_deadline_stopped_hold_20261111/README.md
E12: 최신 전달 PR 코멘트
https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6794927966
E13: 발표 최종 요약 · ba0e315
https://github.com/yjl78963/programming-project-troy/blob/ba0e315f2337b1933dc1a2fd0bb583908721478a/docs/presentation_brief_20261112.md

## 12
마감이 있는 ZoneInfo: 계산과 발행을 분리
권장 시간 35초 / 본문 600초 구성
실제 CARLA에서는 ZoneInfo가 늦어 같은 tick의 Risk가 응답하지 못했습니다. 계산과 발행을 분리하고 25밀리초까지 계산이 끝나지 않으면 직전 확정 후보를 재사용합니다. 확정 후보가 없으면 속도 0의 알려진 정지로 처리합니다. 자차 마스크와 전방·높이·도로 띠 필터, 0.5미터 격자로 계산량도 줄였습니다. 늦은 계산은 다음 상태에 쓰고 같은 틱을 다시 발행하지 않습니다.

근거:
E05: 최신 실제 bag 재생 결과
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/results/zone_deadline_stopped_hold_20261111/README.md
E09: 실행 코드·파라미터
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/src/pp_planning/pp_planning/lidar_zone_trial.py
E13: 발표 최종 요약 · ba0e315
https://github.com/yjl78963/programming-project-troy/blob/ba0e315f2337b1933dc1a2fd0bb583908721478a/docs/presentation_brief_20261112.md

## 13
AEB는 정지 뒤에도 매 틱 속도 0으로 응답
권장 시간 35초 / 본문 600초 구성
AEB의 문제는 정지 순간이었습니다. TTC로 제동하다 정지를 확인하면 hold가 풀렸는데, 그때 Fusion이 모호한 깊이로 발행을 보류하면 AEB 응답도 없어졌습니다. 지금은 정지 뒤에도 속도 0 응답을 유지합니다. 객체가 다시 확인되고 유효한 안전 TTC가 세 틱 연속일 때만 해제하며 빈 목록이나 입력 누락은 안전 횟수에 넣지 않습니다.

근거:
E05: 최신 실제 bag 재생 결과
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/results/zone_deadline_stopped_hold_20261111/README.md
E07: 이전 full-sensor 재생
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/results/full_sensor_replay_20261111/README.md
E09: 실행 코드·파라미터
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/src/pp_planning/pp_planning/lidar_zone_trial.py
E13: 발표 최종 요약 · ba0e315
https://github.com/yjl78963/programming-project-troy/blob/ba0e315f2337b1933dc1a2fd0bb583908721478a/docs/presentation_brief_20261112.md

## 14
두 사람의 모듈을 연결하는 출력 계약
권장 시간 25초 / 본문 600초 구성
모든 메시지는 tick과 시뮬레이션 stamp를 맞춥니다. 단위는 SI이고 CARLA 좌표를 ROS 좌표로 바꾸는 위치도 브리지로 고정합니다. 보행자 정지, 센서 고장 MRM, 노드 입력 누락은 서로 다른 사유입니다. 실제 빈 객체 목록과 발행 보류도 별도 상태로 기록합니다. 이런 계약이 두 사람의 독립 개발을 연결하는 기준입니다.

근거:
E01: 초기 계획발표 · 2026.10.08
original/계획발표_김재원_이용재.pptx
E02: 계획변경·역할조정 · 2026.11.03
sources/PP_계획변경_역할조정.txt
E05: 최신 실제 bag 재생 결과
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/results/zone_deadline_stopped_hold_20261111/README.md
E12: 최신 전달 PR 코멘트
https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6794927966
E13: 발표 최종 요약 · ba0e315
https://github.com/yjl78963/programming-project-troy/blob/ba0e315f2337b1933dc1a2fd0bb583908721478a/docs/presentation_brief_20261112.md
E14: 최종값 갱신 · 11/11 밤
https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6797419008

## 15
계획 일정에서 실제 통합·검증 일정으로
권장 시간 25초 / 본문 600초 구성
초기에는 중간에 인지 데모를 보여주는 구성이었습니다. 현재는 직접 학습과 제어, 판단 통합에 이어 실제 실패를 수정하고 같은 버전 CARLA 재시험까지 진행했습니다. 오늘은 비교 영상과 수치로 진척을 설명하고, 이후 S1 종단과 반복 실험, 표지 인식과 S7을 진행합니다.

근거:
E01: 초기 계획발표 · 2026.10.08
original/계획발표_김재원_이용재.pptx
E02: 계획변경·역할조정 · 2026.11.03
sources/PP_계획변경_역할조정.txt
E03: 현재 README · 역할·목표·범위
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/README.md
E05: 최신 실제 bag 재생 결과
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/results/zone_deadline_stopped_hold_20261111/README.md
E06: fe5 실제 CARLA 재시험
https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6791751467
E13: 발표 최종 요약 · ba0e315
https://github.com/yjl78963/programming-project-troy/blob/ba0e315f2337b1933dc1a2fd0bb583908721478a/docs/presentation_brief_20261112.md

## 16
직접 구현의 효과를 수치로 확인
권장 시간 20초 / 본문 600초 구성
같은 임계값의 재현율은69.6에서83.6퍼센트로14퍼센트포인트 높아졌습니다. 같은2080Ti에서 FP16 추론은7.62에서2.58밀리초입니다. 직접 제어는 횡오차 RMS0.238에서0.109미터, 저크15.4에서4.1로 줄었다고 보고됐습니다.

근거:
E13: 발표 최종 요약 · ba0e315
https://github.com/yjl78963/programming-project-troy/blob/ba0e315f2337b1933dc1a2fd0bb583908721478a/docs/presentation_brief_20261112.md

## 17
CARLA 통합 재시험: S2 세 조건 비교
권장 시간 35초 / 본문600초 구성
발표 요약 §4.1의 최종값입니다. 제안 방식은 4.5 / 8 / 14 m에서 모두 양보 정지했고 충돌은 없었습니다. 최소 중심 간 거리는 5.74 / 5.94 / 6.50 m입니다. 기준 A는 각각 2.61 / 1.74 / 2.62 m, 기준 B는 1.67 / 3.38 / 3.38 m입니다. 기준 A 4.5 m는 아이가 차로에 들어오기 전 통과했고, 8 m는 근접 통과했습니다. 기준 A 14 m는 정지 후 AEB 응답 누락과 latch가 각각 0건이었지만 정지 직후 보행자가 차량에 닿아 충돌 이벤트가 기록됐습니다. 기준 B 4.5 m도 충돌했습니다. 중심 간 거리를 범퍼 여유로 바꾸어 말하지 않습니다. A14의 응답/latch0은 이번 사용자 확인사항과 기존 재시험 보고를 반영한 부가 진단입니다.

발표 수치 기준: ba0e315 / control c322bd0 + trial cb15635
https://github.com/yjl78963/programming-project-troy/blob/ba0e315/docs/presentation_brief_20261112.md
https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6797419008

## 18
CARLA 통합 재시험 결과
권장 시간 45초 / 본문600초 구성
S3는 LiDAR와 크리프를 적용해 승합차 옆을 저속으로 통과했고 입력 누락0틱, route_finished를 기록했습니다. R1은 양보 정지와 충돌 없음, 최소 중심 간 거리5.79 m입니다. R2도 양보 정지와 충돌 없음이며 latch 없이 최소6.70 m였습니다. S1은 경계까지30 km/h 아래로 감속했고 학교 안 최고29.42 km/h입니다. 이는 CARLA 통합 결과이며 bag 재생918틱/428틱과 구분합니다.

질의응답 대비 S1 종료 상태: 스쿨존 진입 시 감속은 정상적으로 동작했고, 구간 내 최고 속도는 29.42 km/h였습니다. 이후 LiDAR가 경로 끝의 구조물을 통로 막힘으로 판단해 경로 종료 지점 약 1.7 m 앞에서 정지했습니다. LiDAR 버전에서는 route_finished가 기록되지 않았고, 지도 기반 버전은 끝까지 주행했습니다.

발표 수치 기준: ba0e315 / control c322bd0 + trial cb15635
https://github.com/yjl78963/programming-project-troy/blob/ba0e315/docs/presentation_brief_20261112.md
https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6797419008

## 19
bag 재생 — AEB 정지 후 응답 누락 4 → 0틱
권장 시간 45초 / 본문600초 구성
여기는 bag 재생 수치입니다. 이전 같은 입력4421~4424틱에서 응답 누락이4→0틱이 됐습니다. 새 bag8129~8556은428틱 응답 누락0, 정지틱8140 이후에도hold를 유지했습니다. 전체428틱은 실제 빈목록333·미발행92·객체있음3으로 구분하며, 미발행은objects0이 아닙니다. CARLA 기준A14 m는 정지 후 응답 누락0건·latch0건이지만 보행자가 닿는 충돌 이벤트가 남았습니다. 제안14 m의 충돌 없음·최소중심거리6.50 m와 구분해 설명합니다.

발표 수치 기준: ba0e315 / control c322bd0 + trial cb15635
https://github.com/yjl78963/programming-project-troy/blob/ba0e315/docs/presentation_brief_20261112.md
https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6797419008

## 20
중간 결과 시연: 화면과 버전을 짝지어 보여주기
권장 시간 20초 / 본문 600초 구성
최종 LiDAR 버전 비교 영상입니다. S3는 크리프가 없으면 멈춰 있지만, 제안은 LiDAR로 가림 후보를 만들고 통과합니다. S2의 제안 대 고정 서행, 제안 대 AEB 영상은 부록에서도 바로 재생할 수 있습니다.

근거:
E13: 발표 최종 요약 · ba0e315
https://github.com/yjl78963/programming-project-troy/blob/ba0e315f2337b1933dc1a2fd0bb583908721478a/docs/presentation_brief_20261112.md
E14: 최종값 갱신 · 11/11 밤
https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6797419008

## 21
다음 단계: 반복 비교와 남은 경계 조건
권장 시간 25초 / 본문600초 구성
반복 실험과 ablation, 가림 해제·재출발 정책, 표지 인식·S7을 다음 단계로 진행합니다. S1 진입 감속은 정상이며, 종료 상태는 질의응답 부록에서 다음과 같이 설명합니다. 스쿨존 진입 시 감속은 정상적으로 동작했고, 구간 내 최고 속도는 29.42 km/h였습니다. 이후 LiDAR가 경로 끝의 구조물을 통로 막힘으로 판단해 경로 종료 지점 약 1.7 m 앞에서 정지했습니다. LiDAR 버전에서는 route_finished가 기록되지 않았고, 지도 기반 버전은 끝까지 주행했습니다.

발표 수치 기준: ba0e315 / control c322bd0 + trial cb15635
https://github.com/yjl78963/programming-project-troy/blob/ba0e315/docs/presentation_brief_20261112.md
https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6797419008

## 22
중간 결론
권장 시간 12초 / 본문 600초 구성
직접 학습과 제어, LiDAR 가림 판단을 실제 CARLA와 원본 재생으로 연결했습니다. 세 타이밍의 선제 양보 정지와 S3 통과를 확인했고, 다음 단계는 경계 조건과 반복 평가입니다. 감사합니다.

근거:
E01: 초기 계획발표 · 2026.10.08
original/계획발표_김재원_이용재.pptx
E02: 계획변경·역할조정 · 2026.11.03
sources/PP_계획변경_역할조정.txt
E05: 최신 실제 bag 재생 결과
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/results/zone_deadline_stopped_hold_20261111/README.md
E12: 최신 전달 PR 코멘트
https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6794927966
E13: 발표 최종 요약 · ba0e315
https://github.com/yjl78963/programming-project-troy/blob/ba0e315f2337b1933dc1a2fd0bb583908721478a/docs/presentation_brief_20261112.md
E14: 최종값 갱신 · 11/11 밤
https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6797419008

## 23
ODD: 고정 경로에서 도로 환경을 넓히는 계획
상세 자료 / 발표 시 필요할 때 참조
이 슬라이드는 초기 계획을 현재 코드·문서·측정 결과와 대조한 상세 자료입니다. ODD: 고정 경로에서 도로 환경을 넓히는 계획의 구현 범위와 미검증 항목을 구분해 설명합니다.

근거:
E01: 초기 계획발표 · 2026.10.08
original/계획발표_김재원_이용재.pptx
E02: 계획변경·역할조정 · 2026.11.03
sources/PP_계획변경_역할조정.txt
E03: 현재 README · 역할·목표·범위
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/README.md
E13: 발표 최종 요약 · ba0e315
https://github.com/yjl78963/programming-project-troy/blob/ba0e315f2337b1933dc1a2fd0bb583908721478a/docs/presentation_brief_20261112.md

## 24
재사용 중심 계획에서 직접 구현·비교로
상세 자료 / 발표 시 필요할 때 참조
이 슬라이드는 초기 계획을 현재 코드·문서·측정 결과와 대조한 상세 자료입니다. 재사용 중심 계획에서 직접 구현·비교로의 구현 범위와 미검증 항목을 구분해 설명합니다.

근거:
E01: 초기 계획발표 · 2026.10.08
original/계획발표_김재원_이용재.pptx
E02: 계획변경·역할조정 · 2026.11.03
sources/PP_계획변경_역할조정.txt
E03: 현재 README · 역할·목표·범위
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/README.md
E08: 검출기 중간 결과·C3 처리 경로
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/docs/results/day49_c3_detection_cache_user_report.json
E10: 김재원 직접 구현 제어기
https://github.com/yjl78963/programming-project-troy/blob/c322bd0/src/pp_bridge/pp_bridge/controller.py
E13: 발표 최종 요약 · ba0e315
https://github.com/yjl78963/programming-project-troy/blob/ba0e315f2337b1933dc1a2fd0bb583908721478a/docs/presentation_brief_20261112.md

## 25
같은 입력과 버전을 다시 실행할 수 있게
상세 자료 / 발표 시 필요할 때 참조
이 슬라이드는 초기 계획을 현재 코드·문서·측정 결과와 대조한 상세 자료입니다. 같은 입력과 버전을 다시 실행할 수 있게의 구현 범위와 미검증 항목을 구분해 설명합니다.

근거:
E01: 초기 계획발표 · 2026.10.08
original/계획발표_김재원_이용재.pptx
E03: 현재 README · 역할·목표·범위
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/README.md
E04: 인터페이스 합의서 · 11/04 이후
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/docs/interface_agreement.md
E05: 최신 실제 bag 재생 결과
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/results/zone_deadline_stopped_hold_20261111/README.md
E13: 발표 최종 요약 · ba0e315
https://github.com/yjl78963/programming-project-troy/blob/ba0e315f2337b1933dc1a2fd0bb583908721478a/docs/presentation_brief_20261112.md

## 26
필수 시나리오와 현재 상태
질의응답·상세 부록
S2는 세조건 양보정지·충돌없음, S3는최종CARLA완주입니다. S5/S6는 이전버전 보고, S7/F1최종폐루프는 후속으로 구분합니다. S1 질문에는 다음과 같이 답합니다. 스쿨존 진입 시 감속은 정상적으로 동작했고, 구간 내 최고 속도는 29.42 km/h였습니다. 이후 LiDAR가 경로 끝의 구조물을 통로 막힘으로 판단해 경로 종료 지점 약 1.7 m 앞에서 정지했습니다. LiDAR 버전에서는 route_finished가 기록되지 않았고, 지도 기반 버전은 끝까지 주행했습니다.

발표 수치 기준: ba0e315 / control c322bd0 + trial cb15635
https://github.com/yjl78963/programming-project-troy/blob/ba0e315/docs/presentation_brief_20261112.md
https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6797419008

## 27
확장·도로·고장 목록을 빠짐없이 관리
상세 자료 / 발표 시 필요할 때 참조
이 슬라이드는 초기 계획을 현재 코드·문서·측정 결과와 대조한 상세 자료입니다. 확장·도로·고장 목록을 빠짐없이 관리의 구현 범위와 미검증 항목을 구분해 설명합니다.

근거:
E01: 초기 계획발표 · 2026.10.08
original/계획발표_김재원_이용재.pptx
E02: 계획변경·역할조정 · 2026.11.03
sources/PP_계획변경_역할조정.txt
E03: 현재 README · 역할·목표·범위
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/README.md
E13: 발표 최종 요약 · ba0e315
https://github.com/yjl78963/programming-project-troy/blob/ba0e315f2337b1933dc1a2fd0bb583908721478a/docs/presentation_brief_20261112.md

## 28
정상 주행·고장 정지·입력 누락은 다른 경로
상세 자료 / 발표 시 필요할 때 참조
이 슬라이드는 초기 계획을 현재 코드·문서·측정 결과와 대조한 상세 자료입니다. 정상 주행·고장 정지·입력 누락은 다른 경로의 구현 범위와 미검증 항목을 구분해 설명합니다.

근거:
E01: 초기 계획발표 · 2026.10.08
original/계획발표_김재원_이용재.pptx
E04: 인터페이스 합의서 · 11/04 이후
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/docs/interface_agreement.md
E09: 실행 코드·파라미터
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/src/pp_planning/pp_planning/lidar_zone_trial.py

## 29
Data · Function · Class: 인지와 브리지
상세 자료 / 발표 시 필요할 때 참조
이 슬라이드는 초기 계획을 현재 코드·문서·측정 결과와 대조한 상세 자료입니다. Data · Function · Class: 인지와 브리지의 구현 범위와 미검증 항목을 구분해 설명합니다.

근거:
E01: 초기 계획발표 · 2026.10.08
original/계획발표_김재원_이용재.pptx
E04: 인터페이스 합의서 · 11/04 이후
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/docs/interface_agreement.md
E09: 실행 코드·파라미터
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/src/pp_planning/pp_planning/lidar_zone_trial.py

## 30
Data · Function · Class: 판단·안전·평가
상세 자료 / 발표 시 필요할 때 참조
이 슬라이드는 초기 계획을 현재 코드·문서·측정 결과와 대조한 상세 자료입니다. Data · Function · Class: 판단·안전·평가의 구현 범위와 미검증 항목을 구분해 설명합니다.

근거:
E01: 초기 계획발표 · 2026.10.08
original/계획발표_김재원_이용재.pptx
E04: 인터페이스 합의서 · 11/04 이후
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/docs/interface_agreement.md
E05: 최신 실제 bag 재생 결과
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/results/zone_deadline_stopped_hold_20261111/README.md

## 31
핵심 판단: 정지 가능성과 선통과 가능성
상세 자료 / 발표 시 필요할 때 참조
이 슬라이드는 초기 계획을 현재 코드·문서·측정 결과와 대조한 상세 자료입니다. 핵심 판단: 정지 가능성과 선통과 가능성의 구현 범위와 미검증 항목을 구분해 설명합니다.

근거:
E01: 초기 계획발표 · 2026.10.08
original/계획발표_김재원_이용재.pptx
E03: 현재 README · 역할·목표·범위
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/README.md
E09: 실행 코드·파라미터
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/src/pp_planning/pp_planning/lidar_zone_trial.py

## 32
역할 변경과 인수인계 계약
상세 자료 / 발표 시 필요할 때 참조
이 슬라이드는 초기 계획을 현재 코드·문서·측정 결과와 대조한 상세 자료입니다. 역할 변경과 인수인계 계약의 구현 범위와 미검증 항목을 구분해 설명합니다.

근거:
E01: 초기 계획발표 · 2026.10.08
original/계획발표_김재원_이용재.pptx
E02: 계획변경·역할조정 · 2026.11.03
sources/PP_계획변경_역할조정.txt
E04: 인터페이스 합의서 · 11/04 이후
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/docs/interface_agreement.md
E12: 최신 전달 PR 코멘트
https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6794927966
E13: 발표 최종 요약 · ba0e315
https://github.com/yjl78963/programming-project-troy/blob/ba0e315f2337b1933dc1a2fd0bb583908721478a/docs/presentation_brief_20261112.md

## 33
평가 설계: 같은 조건·다른 책임을 비교
상세 자료 / 발표 시 필요할 때 참조
이 슬라이드는 초기 계획을 현재 코드·문서·측정 결과와 대조한 상세 자료입니다. 평가 설계: 같은 조건·다른 책임을 비교의 구현 범위와 미검증 항목을 구분해 설명합니다.

근거:
E01: 초기 계획발표 · 2026.10.08
original/계획발표_김재원_이용재.pptx
E03: 현재 README · 역할·목표·범위
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/README.md
E04: 인터페이스 합의서 · 11/04 이후
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/docs/interface_agreement.md
E05: 최신 실제 bag 재생 결과
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/results/zone_deadline_stopped_hold_20261111/README.md
E13: 발표 최종 요약 · ba0e315
https://github.com/yjl78963/programming-project-troy/blob/ba0e315f2337b1933dc1a2fd0bb583908721478a/docs/presentation_brief_20261112.md

## 34
학습·경량화: 같은 임계값과 장치로 비교
상세 자료 / 발표 시 필요할 때 참조
이 슬라이드는 초기 계획을 현재 코드·문서·측정 결과와 대조한 상세 자료입니다. 학습·경량화: 같은 임계값과 장치로 비교의 구현 범위와 미검증 항목을 구분해 설명합니다.

근거:
E13: 발표 최종 요약 · ba0e315
https://github.com/yjl78963/programming-project-troy/blob/ba0e315f2337b1933dc1a2fd0bb583908721478a/docs/presentation_brief_20261112.md

## 35
초기 계획의 전 항목을 대조해 기록했다
상세 자료 / 발표 시 필요할 때 참조
이 슬라이드는 초기 계획을 현재 코드·문서·측정 결과와 대조한 상세 자료입니다. 초기 계획의 전 항목을 대조해 기록했다의 구현 범위와 미검증 항목을 구분해 설명합니다.

근거:
E01: 초기 계획발표 · 2026.10.08
original/계획발표_김재원_이용재.pptx
E02: 계획변경·역할조정 · 2026.11.03
sources/PP_계획변경_역할조정.txt
E03: 현재 README · 역할·목표·범위
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/README.md
E05: 최신 실제 bag 재생 결과
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/results/zone_deadline_stopped_hold_20261111/README.md

## 36
주요 근거와 자료 기준
상세 자료 / 발표 시 필요할 때 참조
이 슬라이드는 초기 계획을 현재 코드·문서·측정 결과와 대조한 상세 자료입니다. 주요 근거와 자료 기준의 구현 범위와 미검증 항목을 구분해 설명합니다.

근거:
E01: 초기 계획발표 · 2026.10.08
original/계획발표_김재원_이용재.pptx
E02: 계획변경·역할조정 · 2026.11.03
sources/PP_계획변경_역할조정.txt
E05: 최신 실제 bag 재생 결과
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/results/zone_deadline_stopped_hold_20261111/README.md
E12: 최신 전달 PR 코멘트
https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6794927966
E13: 발표 최종 요약 · ba0e315
https://github.com/yjl78963/programming-project-troy/blob/ba0e315f2337b1933dc1a2fd0bb583908721478a/docs/presentation_brief_20261112.md
E14: 최종값 갱신 · 11/11 밤
https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6797419008

## 37
실적은 실행 가능한 코드와 증거로 남겼다
상세 자료 / 발표 시 필요할 때 참조
실적은 코드와 근거로 남겼습니다. 8개 ROS 패키지를 빌드했고 관련 코어와 ROS 검사를 통과했습니다. 새 원본 두 개와 이전 두 개를 재생했으며, 틱별 CSV와 재실행 명령을 코드와 같은 커밋에 올렸습니다. 검사 개수 자체를 주행 성능이나 독립 실험 수로 설명하지는 않습니다.

근거:
E05: 최신 실제 bag 재생 결과
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/results/zone_deadline_stopped_hold_20261111/README.md
E12: 최신 전달 PR 코멘트
https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6794927966
E13: 발표 최종 요약 · ba0e315
https://github.com/yjl78963/programming-project-troy/blob/ba0e315f2337b1933dc1a2fd0bb583908721478a/docs/presentation_brief_20261112.md

## 38
bag 재생 — LiDAR 후보와 발행 마감
질의응답·상세 부록
bag 재생 결과입니다. ZoneInfo918/918틱, 누락·중복0, worker 처리 최대31.96 ms/p9513.68 ms입니다. 후보ID9, s_start52 m/s_end58 m, lateral_gap0.491576 m를 유지했습니다. 새 원본은ego s≈53.07 m까지이며, 이전 bag으로52.7~61 m 구간도 별도 확인했습니다. 이 수치는 새 CARLA 완주와 다른 증거입니다. CARLA S3는 최종 cb15635 재시험에서 입력 누락0틱·route_finished가 보고됐습니다.

발표 수치 기준: ba0e315 / control c322bd0 + trial cb15635
https://github.com/yjl78963/programming-project-troy/blob/ba0e315/docs/presentation_brief_20261112.md
https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6797419008

## 39
실제 LiDAR: 가림 차량 인식
질의응답·상세 부록
s3_lidar_topview_cb1.png는 승합차에 접근하는 세 지점(ego s=35 /45 /52 m)의 실제 점군을 위에서 본 그림입니다. 파랑은 장애물 높이 점군, 초록은자차입니다. 뒤·옆면이 L자로 보이는 형상을 설명합니다. 지도에서 차량 위치를 주입한 그림과 구분합니다.

발표 수치 기준: ba0e315 / control c322bd0 + trial cb15635
https://github.com/yjl78963/programming-project-troy/blob/ba0e315/docs/presentation_brief_20261112.md
https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6797419008

## 40
영상 비교: 제안 방식 vs 고정 서행
상세 자료 / 발표 시 필요할 때 참조
이 슬라이드는 초기 계획을 현재 코드·문서·측정 결과와 대조한 상세 자료입니다. 영상 비교: 제안 방식 vs 고정 서행의 구현 범위와 미검증 항목을 구분해 설명합니다.

근거:
E13: 발표 최종 요약 · ba0e315
https://github.com/yjl78963/programming-project-troy/blob/ba0e315f2337b1933dc1a2fd0bb583908721478a/docs/presentation_brief_20261112.md
E14: 최종값 갱신 · 11/11 밤
https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6797419008

## 41
영상 비교: 제안 방식 vs 반응형 AEB
상세 자료 / 발표 시 필요할 때 참조
이 슬라이드는 초기 계획을 현재 코드·문서·측정 결과와 대조한 상세 자료입니다. 영상 비교: 제안 방식 vs 반응형 AEB의 구현 범위와 미검증 항목을 구분해 설명합니다.

근거:
E13: 발표 최종 요약 · ba0e315
https://github.com/yjl78963/programming-project-troy/blob/ba0e315f2337b1933dc1a2fd0bb583908721478a/docs/presentation_brief_20261112.md
E14: 최종값 갱신 · 11/11 밤
https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6797419008

## 42
잠정 목표와 현재 확인 범위를 분리
상세 자료 / 발표 시 필요할 때 참조
목표와 확인 수준을 나눴습니다. 최신 제안 방식은 세 타이밍에서 충돌 없이 정지했고 스쿨존 속도 초과도 없습니다. 다만 중심거리를 범퍼 여유로 바꾸지 않고, S3의 정확한 통과 시간 증가율과 전체 파이프라인50밀리초 목표는 별도로 평가합니다. S1도 감속은 됐지만 끝까지 완주한 것은 아닙니다.

근거:
E01: 초기 계획발표 · 2026.10.08
original/계획발표_김재원_이용재.pptx
E03: 현재 README · 역할·목표·범위
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/README.md
E05: 최신 실제 bag 재생 결과
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/results/zone_deadline_stopped_hold_20261111/README.md
E06: fe5 실제 CARLA 재시험
https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6791751467
E08: 검출기 중간 결과·C3 처리 경로
https://github.com/yjl78963/programming-project-troy/blob/cb15635b2554aee89bd4ed84ca5c1914d4421980/docs/results/day49_c3_detection_cache_user_report.json
E13: 발표 최종 요약 · ba0e315
https://github.com/yjl78963/programming-project-troy/blob/ba0e315f2337b1933dc1a2fd0bb583908721478a/docs/presentation_brief_20261112.md
E15: 최종 cb1 CSV 10개 직접 대조
pp_share/pp_runs/integ/share_20261111_csv.tar.gz → sources/final_csv/

## 43
질의응답 — S1 종료 상태
질의응답·상세 부록
스쿨존 진입 시 감속은 정상적으로 동작했고, 구간 내 최고 속도는 29.42 km/h였습니다. 이후 LiDAR가 경로 끝의 구조물을 통로 막힘으로 판단해 경로 종료 지점 약 1.7 m 앞에서 정지했습니다. LiDAR 버전에서는 route_finished가 기록되지 않았고, 지도 기반 버전은 끝까지 주행했습니다.

발표 수치 기준: ba0e315 / control c322bd0 + trial cb15635
https://github.com/yjl78963/programming-project-troy/blob/ba0e315/docs/presentation_brief_20261112.md
https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6797419008