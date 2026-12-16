# 이용재 주행 전 잔여 범위 종료 기록 — 2026-12-09 V2

이 기록은 필수 발표 시나리오와 기존 D/E/G/B/C 요청의 로컬 구현·결정 범위다. 실제 CARLA 성공이나 팀원의 운용 합의가 완료됐다는 기록은 아니다. 최종 설치·실행 절차는 [최종 통합 전달](final_handoff_20261209.md)이다.

## 요청 근거

- 김재원(kkjjww62)의 [D/E/B/C 요청](https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6762221968): 5틱 회복, E1+E2 가시성, 관측 기반 양보 해제, 곡선/자세.
- [곡선과 반대편 관측](https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6741816946), [센서 ROI·5프레임·지도 비교](https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6764116643), [후면 후보·품질 전달](https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6767739105).
- [매틱 기한·이전 확정 후보·AEB 정지 유지](https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6791751467).
- 최신 [preview/tolerance와 크리프 실험 요청](https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6916006715): 40m/0.5m/1.5m/s², 허용1m, 크리프1/1.5/2/3m/s × 거리2/3/4.5m, 횡0.5m, 가림 없는 기준, 반응1초 유지.

## 구현과 확인

| 항목 | 이번 전달본의 결정·구현 | 로컬 확인 | 실주행에서 확인할 사실 |
|---|---|---|---|
| D 회복 | 최종 launch recovery_ticks=5; 정상5틱 연속 조건 | recovery5 ROS 16경우 | 센서 중단 후 실제 복구·수동 reset |
| E1+E2 | 크리프 + 신선한 LiDAR 양의 ray 5프레임; 캐시 cleared 금지 | visibility 코어·ROS 캐시 검사·원본830틱 | 센서 ray 밀도·창 가정의 적합성과 실제 재가속 |
| B 양보 | 반대편 긍정 관측1초, 미검출 해제 금지 | yield 단위·ROS 회귀 | S2/S7 양보 후 실제 재출발 |
| C 곡선/자세 | bounded swept + full quaternion, 지원 범위 밖 보류 | swept 코어·곡선/tilt/범위/품질 ROS | 실제 경로와 센서 기울기에서 회피 성능 |
| G 센서 후보 | 정지5프레임·후면복구·gap; 횡오프셋 반영 | 기하 단위·원본 후보 ID/통과 구간 안정 | S1 차단 원인, 지도 대비 경계≤1m |
| A/F 접근 | preview40m,step0.5m,a_follow1.5,stopmargin 허용1m | 기존 preview/tolerance 회귀 유지 | S3 접근 emergency0·감속≤3 |
| 크리프 실험 | 12보행자+4가림S3+1무가림, 횡0.5m, 3방식=51/seed | 조건 생성·오프셋 기하·plan 검사 | 실제 속도/안전/통과시간에 따른 선택 |
| S7 두 번째 출현 | final_restart_0p2를 최종 선택, legacy1m/s 보존 | 실제 scenario.update 트리거 회귀 | actor2 출현·재제동·재출발 |
| 속도 격자 | 초기 차량 속도 설정, 진입 허용±max(.15,5%), 출현 속도 별도 | 초기화 mock·band·90조건 | 진입 band·실제 제동능력 |
| 회피 불가 정의 | 정지 모델만 사전 표시, 충돌 불가피 제외0개 | 부족 거리≠불가피·빈 제외 목록 | 물리 검증 전 임의 충돌 제외 없음 |
| 품질·인터페이스 | 기존 Object 유지, confidence0/num_points0 미확정; 지원된 제공자 사용 | partial Fusion/Risk/AEB 회귀 | 같은 소스 전체 설치와 실제 모델 품질 |
| 성능 | 인지+판단 구간 계측; native ray·GIL switch1ms | 원본830틱 계산48.764ms 이하·발행28.268ms 이하 | 최신 전체 파이프라인50ms·20Hz |
| 결과 수집·분석 | bag·시나리오·소스/모델/물리·영상·형상/가시성·F1 원인 사슬 | 평가/직렬화·변조 거부·배치 검증 | 주행 산출물의 누락·실패 포함 최종 결과표 |

E2는 최소 보행자 반경0.3m 등 명시적 기하 가정하의 보수 검사다. 미지원 곡률·점군 부재·불충분한 ray는 해제하지 않는다. 지도 참조와 GT는 평가에만 사용한다. 센티널은 이 소스에 포함된 생산자·소비자 전체 설치 조건이며 혼합 버전 호환을 주장하지 않는다.

## 완료 범위와 이후 업무

미결정으로 남겨놓은 로컬 항목은 없다. 선택한 정책과 임계값은 final_experiment_policy.py 및 final_validation_runtime.json에 고정하며 audit_final_scope.py가 점검한다. 최종 패키지는 전체 로컬 검사와 별도 폴더 설치·8패키지 빌드를 통과한 뒤 배포한다.

김재원이 CARLA에서 고정 실행표로 주행·수집한다. 이후 이용재가 실제 결과를 분석하고 발견된 실패를 수정하며 발표 결과표·영상·자료를 확정한다. 이것은 아직 실행하지 않은 실주행 이후 업무다. S4/S8~S13/F2~F5는 원래 README의 선택 항목으로 이번 필수 시연 범위 밖이다.
