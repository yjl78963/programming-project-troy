# 인터페이스 구현 대조와 미해결 항목

## 2026-12-09 최종 전달본의 적용 기준

아래 본문은 초기 체크포인트의 역사 기록이다. 현재 설치·실행은 [최종 통합 전달](final_handoff_20261209.md), 요청별 종료 판단은 [범위 종료 기록](final_scope_closure_20261209.md), 고정 결정은 scripts/final_experiment_policy.py를 따른다. 아래의 “map만 구현”, “provider 미연결”, “첫 관측 전체 보류”, “추가 구현 필요”는 현재 최종 profile의 상태를 뜻하지 않는다.

현재 최종 profile은 센서 LiDAR 후보+양의 ray E2, 제공자 연결, 미확정 Object 센티널(confidence=0,num_points=0), 관측 기반 양보, 5정상틱 회복, bounded swept AEB를 활성화한다. 메시지 필드 추가 없이 현재 소스 전체의 생산자/소비자를 함께 설치한다. Risk/AEB는 센티널 속도를 정상 정지로 쓰지 않는다. 센서 best-effort와 제어 reliable/keep-last5, 같은 호스트 SHM을 사용하며 전체 기기 네트워크 새 계약을 확정하지 않는다. Supervisor MRM은 자동 만료로 풀지 않는다. 지원 밖 조건은 미확인 보호 처리한다. 실제 전체50ms 및 물리 성능은 CARLA 결과로 확인한다.

## 과거 체크포인트 기록

공동 인터페이스 원본은 [interface_agreement.md](interface_agreement.md)다.
이 문서는 `b3a2a26`의 합의서·실제 `pp_msgs/msg/*.msg`와 이용재 프로토타입을 대조한 구현 기록이다.
기존 Word 문서와 초기 제안보다 공동 원본이 우선한다. 이 체크포인트는 공동 합의서와 메시지 타입을 변경하지 않는다.

## 기존 합의와 현재 구현

| 항목 | 원본 계약과 대조 결과 |
|---|---|
| 입력 | `/ego/state` EgoState, `/perception/detections` Detection2DArray, Image/CameraInfo/PointCloud2 및 TF의 기존 타입 사용 |
| 추정 | `/perception/objects` ObjectArray; Object의 position·velocity는 map, position은 bottom_center; person 중심 구현 |
| 지도·구역 | `/map/route` Path, `/map/zones` ZoneMap, `/map/static_obstacles` ObstacleArray → `/planning/zone_info` ZoneInfo 및 source=zone 요청 |
| 가림 | 기존 `ZoneInfo.occlusions` 사용. 별도 OcclusionArray 타입은 만들지 않음. 현재 occluder_source=map만 구현 |
| 위험·AEB | `/planning/risk` RiskState와 `/planning/speed_requests` SpeedRequest; source는 risk/aeb_baseline |
| 감시 | `/system/health` SensorHealth, camera_front/lidar_top 이름으로 SensorStatus 검색; 출력 tick/header는 Ego 기준 |
| 최종 명령 | `/control/target_speed` TargetSpeed, `/system/mode` DrivingMode; 정상 입력 최소 속도·emergency 논리합 |
| 방식 | proposed=zone+risk+health, aeb=zone+aeb_baseline+health, fixed_slow=zone+health |
| 복구 | `/system/estop` Bool, `/system/reset` Empty; 센서 복구만으로 출발하지 않음. 정지·정상 입력·리셋 조건 검사 |
| GT | 제어용 세 패키지에서 `/sim/gt/*`를 구독하지 않음. 평가 라이브러리만 GT bag 메시지를 읽음 |

메시지 필드는 원본 타입을 그대로 사용한다. 거리(distance)는 base_link 기준 거리이고 차량 전면 정지 여유와 구분한다.
ObjectArray의 header/tick을 원소가 공유한다. Detection2D 박스와 Actor.visible_bbox는 영상 좌상단 원점의 px 단위다.
Actor.visible_pixels/visible_bbox가 추가된 메시지 정의를 사용하며 이전 정의로 기록한 bag의 호환성을 가정하지 않는다.

## 단위·좌표·시각

- m, s, m/s, m/s², rad를 사용한다. CARLA → ROS 좌표 변환은 브리지에서 수행한다.
- TF는 map → base_link → camera_front → camera_front_optical 및 base_link → lidar_top이다.
  optical은 x 오른쪽/y 아래/z 전방이며 CameraInfo 및 검출 헤더를 해당 프레임으로 검사한다.
- Supervisor 결합 키는 tick이다. 헤더 시각은 Ego에서 복사하며 같은 tick의 stamp 일치도 추가 유효성 검사로 확인한다.
- Image/CameraInfo/PointCloud2의 header.stamp를 해당 Ego tick과 연결한다. 센서 시각의 TF를 사용한다.
- 일반 실행은 use_sim_time=true와 녹화된 `/clock`을 사용한다. 이 bag 재생에는 `--clock`을 추가하지 않는다.
- 일부 기존 코어/초기 ROS 단독 검사는 시스템 시각을 쓰고, 파이프라인/bag 검사는 합성 `/clock`을 쓴다.
  해당 검사 스크립트가 정한 시간을 따른다. 처리 기한은 steady/monotonic으로 측정한다.
- 전체 응답 0.8초, Fusion 0.4초, Risk 0.6초 등은 개발 예산이다. 실측 50ms 목표 달성을 뜻하지 않는다.

## 원본과 차이가 있어 후속 검토할 실행 조건

원본은 주기 토픽 reliable/keep-last-5를 명시한다. Supervisor는 depth=5/reliable을 사용한다.
다른 프로토타입 노드는 일부 depth=20을 사용하고, Fusion·Health의 센서 구독은 best-effort다.
reliable 브리지 발행자와 연결 가능한 요청 QoS지만 원본과 완전히 같은 설정은 아니다.
합성 ROS 검사에서 확인한 이 설정을 이번에는 유지한다. 실제 센서 크기·지연을 측정한 뒤 QoS를 정합할 예정이다.
`/perception/fusion_status`, `/planning/aeb_status`는 개발 진단용 DiagnosticArray이며 새 제어 계약으로 확정하지 않는다.

합의서의 두 기기 domain=42 네트워크 설정은 아직 제안으로 남아 있다. 검증 wrapper의 80대/91 domain과
멀티프로세스 loopback XML은 단일 기기 시험 격리 설정이다. 네트워크 제안을 이 PR에서 확정하지 않는다.
최신 main의 sensors.yaml은 64채널이다. 11/3 샘플은 안내문상 32채널이므로 실제 bag의 meta.yaml·CameraInfo·TF를 기준으로 기록한다.

## 추가 합의·구현이 필요한 항목

| 항목 | 현재 동작 | 필요한 결정과 영향 |
|---|---|---|
| 첫 관측 속도 품질 | 미확정 속도에서 ObjectArray 발행을 보류; 판단 입력 기한 검사 | observed/velocity_valid/last_observed/session 등 필드 또는 별도 품질 전달 규약. 타입 변경 시 검출·추적·Risk·AEB·bag 호환에 영향 |
| 실제 지면·발 조건 | Fusion의 ground_provider/feet_provider가 일반 CLI에서 미연결 | 제공 담당·유효 범위·가림/잘림의 보류 기준. YAML만으로 제공되지 않음 |
| 법규·도로 문맥 | Risk의 rule/profile/road provider가 일반 CLI에서 미연결 | 횡단보도·도로 가장자리·양보 조건의 입력 경로. 합성 상수 provider를 실환경 사실로 쓰지 않음 |
| 소실 보행자·재시작 | 빈 검출만으로 양보 해제하지 않음; 세션 역행 시 캐시 초기화 | 가시성 확인과 운영 복구·노드 세션 식별 계약 |
| 센서 기반 가림 | map 모드만 구현 | 차량 형상·정지 상태·품질 전달 후 perception 모드 구현 |
| 선통과 | 진단 계산 존재, 현재 허용 속도 선택은 정지 상한 중심 | 선통과 운용 정책·안전 조건 및 실험 |

새 필드나 타입 변경은 [공동 합의서의 변경 절차](interface_agreement.md#8-변경-절차와-합의할-열린-질문)를 따른다.
이번 공유는 기존 구현과 검사 재현이며 추가 통합 구현은 후속 작업이다.
실행 방법과 검증 범위는 [prototype_checkpoint.md](prototype_checkpoint.md), 정책 상세는
[pipeline_pending_decisions.md](pipeline_pending_decisions.md)를 참고한다.
