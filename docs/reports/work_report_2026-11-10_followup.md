# 11/10 작업 보고 후속 — 실제 LiDAR·AEB 결과 대응

기존 [누적 보고서](work_report_2026-11-10.md) 작성 후 도착한 [PR 댓글 6767739105](https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6767739105)를 반영했다. 댓글 갱신 시각은 2026-11-10 22:05:02 한국 시간이다. 기존 보고서는 당시 스냅샷으로 보존한다.

## 추가로 보고받은 사실

팀원은 control bf12c9e / trial 37bd81f의 실제 S3 LiDAR 시험에서 후보 확정0, ZoneInfo 없는 틱525, 일시 정지52회, s=33.68 정지 이후 INVALID_EGO 778틱을 보고했다. 원시 LiDAR는 1,120틱이고 기록 간격은 0.05초로 일정했다고 보고했다. 이는 인식 계산시간이나 실시간 처리율을 독립 검증한 값이 아니다.

제시한 원인은 정지 반동 속도 −0.052m/s, 뒷면 위주의 점군에 맞지 않는 길이·격자 연결 조건, 정지 확인 대기 중 ZoneInfo 미발행이다.

AEB 14m 재녹화에서는 273059~273069의 11틱 중 Fusion 보류9, tilt 거부2로 보고됐다. 두 tilt tick의 pitch는 0.0303/0.0258rad이고 yaw_rate<0.005, 감사 결과는 TILT_ONLY로 보고됐다. 차량 정지273066~67, latch273069, 접촉 이벤트273070이다. 이전 보고의 721xxx 실행과 별도 기록이다.

위 내용은 팀원 보고이며 원본 bag과 감사 결과 파일은 이 작업공간에서 직접 읽지 않았다. [원문·해시·발췌](../../shared/integration_recovery_2026-11-10/TEAM_REPORTED_FINDINGS.json)를 보존한다.

## 준비한 수정 시험

| 요청 | 변경 |
|---|---|
| 1 | Supervisor·Risk·AEB 속도 정규화 범위 −0.2~0m/s 일치. 원본 Ego 메시지를 바꾸지 않고 복사본에 적용 |
| 4b | 선택형 AEB max_tilt=.05rad. 기존 yaw profile·TTC·제동 설정 유지 |
| 2 | 종방향2m/횡방향.5m 연결, 폭1m·높이1.2m·점6 뒷면 기준, 가까운 끝 정지 판정, s_end 최소6m·단조 확장 |
| 4a | 확인된 위치 발행, 미확인 박스와 유일하게 연결한 직전 위치를 속도0·불확실 품질로 유지. 측정 시각과 관측 횟수는 갱신하지 않고 객체 age만 경과 틱에 맞춰 보존. 급제동 중 빈 검출도 기존2틱 누락 범위에서 불확실 객체로 유지 |
| 3 | 정지 확인 전 후보도 cleared=false ZoneInfo로 발행. 유효한 빈 입력과 센서·TF·헤더 오류 구분 |

Object 메시지와 보호된 통합 원본은 변경하지 않았다. 불확실 객체의 confidence/num_points와 fusion_status 진단을 사용하고, AEB는 AEB_UNCONFIRMED_OBJECT_STOP 요청을 발행한다. 명시적 불확실성을 정상 속도 또는 새 측정으로 취급하지 않는다.

실행 소스는 **490797adc00d41da5b64b7ca03b48ee6fe35d556**, 새 선택값은 **integration_recovery:=true**다. response_grace=true가 필요하고 기본값은 false다. 현재 실행을 종료한 뒤 새 프로세스로 시험하며 진행 중 설정 변경은 허용하지 않는다.

## 검증 및 남은 작업

새 순수26개와 실제 ROS 노드14개, 총40개를 확인했다. Fusion→AEB→Supervisor의 위치 유지·정지 응답·재관측 복구와, LiDAR→Risk→Supervisor의 확정 전 응답·보행자 정지 우선을 포함한다. 별도 작업본에서 실제 설치기와 실행기를 검증했다.

기존 크리프·LiDAR50개, 기본 회귀48개, 응답 누락 순수16/ROS20개, launch 조합·보호51개, 설치기 보호6+7개를 확인했다. 각 검사 범위는 중복되므로 독립 실험 횟수로 합산하지 않는다. [최종 검증 기록](../../shared/integration_recovery_2026-11-10/VERIFICATION.json)에 소스와 제공자 해시를 남긴다.

팀원의 기존 CARLA 환경에서 S3 proposed/lidar, S2 14m AEB/map, proposed 및 R1/R2를 재시험해야 한다. 최소6m는 추정 길이이며 후보 오차1m·완주·충돌 방지·실시간20Hz의 실제 목표는 아직 확정하지 않았다.

[설치 ZIP·실행 안내](../../shared/integration_recovery_2026-11-10/README.md)와 [결과 입력표](../../shared/integration_recovery_2026-11-10/RESULTS.csv)를 공유 폴더에 준비했다. 팀원 전달 문안은 저장했으며 자동 게시하지 않았다.
