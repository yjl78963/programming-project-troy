# 실제 결과를 받으면 확인할 순서

이 문서는 이용재의 결과 검토 준비물이다. 새 실제 결과는 아직 들어오지 않았다. 빈 표를 통과 결과로 해석하지 않는다.

## 먼저 받을 것

첫 S3 proposed 한 건부터 받는다. 적용 BACKUP_DIR의 installation.json, 사전검사 summary.json/index.html, 전체 실행 명령, scenario YAML·모델 해시, 기존 CSV·터미널 로그·영상, RECORD_DIAGNOSTICS.sh의 TRACE_DIR를 함께 보존한다. bag은 Ctrl+C로 마감한 뒤 metadata.yaml과 모든 db3 파일을 전달한다.

기록 스크립트에는 grace 상태뿐 아니라 `/control/cmd`, `/sim/events`도 추가했다. 실제 주행 여부·충돌·완주 이벤트를 대조하는 데 쓰되 이벤트가 빠졌다면 기존 전체 녹화/CSV와 보완한다. 관측 전용 bag 하나만으로 기록 완전성을 가정하지 않는다.

## 검토표

| 확인 | 필요한 근거 | 해석 |
|---|---|---|
| 적용 버전 | 설치 manifest의 revision=4bd1995…, 실제 새 Supervisor 파라미터 10/0.5 | workspace HEAD가 control 커밋이어도 추가 설치 manifest로 trial을 확인 |
| 조건 일치 | scenario 해시·seed·model/conf·controller·half·락스텝·속도 설정 | response_grace 외 조건이 다르면 단순 전후 효과로 해석하지 않음 |
| 단발 응답 누락 | 같은 tick의 speed_requests, target, grace reason/count | 누락 틱은 목표 0/emergency=true, 짧은 누락 자체로 지속 latch되지 않아야 함 |
| 신선한 응답 복귀 | 다음 tick/stamp 일치와 RESPONSE_RECOVERED, risk/AEB 판단 | 복귀 응답이 급정지이면 계속 멈추는 것이 정상. 재가속과 구분 |
| 실제 진행/정지 | ego 궤적·control/cmd·CSV·영상 | target 값만으로 차량 재출발·정지 거리를 판정하지 않음 |
| 충돌·완주 | sim/events와 영상·기존 CSV 및 녹화 완전성 | 이벤트 부재를 자동으로 충돌 0/완주로 바꾸지 않음 |
| 최소 거리 | 측정 좌표·대상·자차 전면/보행자 외곽 정의 | 중심 거리/검출 Object.distance를 전면 정지 여유로 사용하지 않음 |
| S1 구역 속도 | 경계 통과 tick의 원본 속도 | 팀 보고 30.6km/h는 목표 30km/h보다 높음. 100% 준수 주장 전에 원본 대조 필요 |

11번째 누락·시간 한계·health/zone/estop 경계는 합성 검사로 확인했다. 실제 보행자 장면에서 긴 누락을 인위적으로 주입하는 일을 이번 재시험에 추가하지 않는다.

## 기존 결과를 비교에 쓸 조건

기존 control 6229322 + trial d08ad58, conf 0.7의 S2/S3는 팀원 보고다. 같은 scenario·seed·controller·half·속도 조건임이 확인되면 기존 정책 자료로 쓸 수 있다. 제안 방식 기존 정지는 INPUT_MISSING latch였으므로 PEDESTRIAN_YIELD 성공 표로 분류하지 않는다. AEB 14m의 늦은 검출 후 충돌도 실패 사례로 남긴다. 각 1회 실행은 평균 성능·통계적 우위를 입증하지 않는다.

## 발표용 결과 정리

RESULTS.csv의 PENDING을 실제 검토 결과로 바꾸고 근거 경로를 채운다. 미리 넣은 커밋·conf·속도 값은 기준 조건이며 실제 실행과 설치 기록으로 확인한다. SOURCE/REFERENCE 조건과 실제 실행값을 VERSION_FREEZE.json에 기록한다. 검토한 CSV/영상과 일치하는 숫자만 발표 표에 옮긴다. 원본 형식을 모르는 CSV를 기존 그래프 도구에 바로 넣지 않는다. 기존 driving JSON 평가·plot 도구는 명시적 변환 입력과 출처 확인 후에 사용한다.

실패하면 발생 tick과 최초 reason을 먼저 확인한다. A 범위(응답 누락 복구/엄격한 오류 latch)의 문제인지, B 양보 해제나 C 곡선 모델처럼 발표 뒤 범위인지 구분한다. A 수정이 생기면 해당 의미 있는 회귀를 다시 확인하고 실제 재시험 버전을 따로 남긴다.
