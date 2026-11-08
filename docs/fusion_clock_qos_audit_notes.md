# D45 clock QoS 대기열·기한 분석

작성일: 2026-11-08 KST.

D44 사용자 HTML과 전체 12.8MB summary 및 완료 출력을 확인했다. BEST_EFFORT는 882/882개를 보존했고 50ms 초과는 103개였다. RELIABLE은 880/882개 일치, COMPUTE_DEADLINE 거부 2개, 50ms 초과 237개였다. 모든 별도 누락 시험은 3개 거부·17개 복구를 유지했고 미수신·중복·정상 객체·입력 재전송은 0이었다. 두 방식 모두 NOT_READY이다. 사용자 기록에서 RELIABLE을 채택할 근거가 없으며 기존 진단 기준을 유지한다. 완료 표시를 전체 출력 보존으로 해석하지 않는다.

RELIABLE의 초과 237개 중 ego_to_first_drain이 가장 긴 것은 179개였다. 첫 drain까지 10ms 이상인 217개 모두 해당 구간의 95% 이상이 바로 앞 프레임의 수신→수신 trace 끝 구간과 중첩됐다. 이는 선행 프레임 진행과 겹쳤다는 관측이며 실제 queue 전용 대기·CPU 점유·DDS 원인을 분리한 결과는 아니다. 실행 시점과 부하 차이는 남는다.

거부 tick 20158/20159는 최초 Ego 수신부터 지면 진입까지 각각 399.206580/374.901460ms를 썼다. 원래 400ms 기한 중 잔여는 0.793420/25.098540ms였고 이후 지면·준비·core 시도 뒤 만료됐다. core_calls는 계산 시도 횟수이며 결과 채택 의미가 아니다. D44의 만료 진단 정리 flag가 true이고 거부 상태는 유지됐다. 만료 시점 캐시 스냅샷의 fresh=false만으로 계산 진입 시 입력 부재를 단정하지 않는다.

D45는 저장된 결과만 읽는 독립 Python 표준 라이브러리 스크립트다. 새 ROS 재생·빌드·정책 변경·기한 연장은 하지 않는다. 모든 원본과 누락 시험 행을 검사해 요약·구간 합계·시간 순서·clock 수신/적용 대응·QoS 단일 요인·보호·피드백 및 기존 출력/READY 판정을 다시 집계한다. 안전 거부와 불완전 trace도 별도로 허용하되 성공 출력으로 바꾸지 않는다. 미수신 또는 분석에 필요한 구조 불일치는 중단한다.

선행 중첩은 [현재 Ego 수신, 현재 첫 drain]과 [직전 Ego 수신, 직전 수신 trace 끝]의 교집합 길이다. 전후 2개 맥락은 같은 회차·방식 안에만 둔다. clock의 정확 목표 stamp 관측은 결과 생성까지의 callback 사전 기록이며 wire 손실 수가 아니다. ready 경계 뒤 실제 clock 적용·적용 후 최초 도달 관측·clock stamp 앞섬을 중첩 보조 값으로 보존한다. wall−thread CPU는 음수도 남기며 합산하지 않는다. wait 관측 횟수는 기간이나 특정 구간의 원인이 아니다. 10ms·95% 경계는 설명용이며 기존 READY 기준을 바꾸지 않는다.

출력은 index.html, summary.json, frames.csv, queue_context.json이다. CSV에는 원본 1764개 전체를, context JSON에는 사용자 기록의 모든 초과·거부 340개와 전후 맥락을 남겼다. 거부 2개는 모두 초과 집합에도 포함돼 중복으로 추가하지 않았다. 실제 사용자 MCAP는 재생하지 않았다.

SHA 검증은 사용자 실행 시 D44의 모든 원본 경로와 이전 D43 연결을 그대로 검사한다. 클라우드의 업로드 분석은 원래 노트북 경로가 없어 그 파일들을 검증했다고 주장하지 않는다. 사용자 runner와 clock QoS node는 로컬과 일치한다. 비교 가능한 프로젝트 파일 54개 중 53개가 일치했고 기존 audit_protected_dispatch_latency.py의 해시 1개는 달랐다. 차이는 사용자 결과 기록에 보존했다. D45는 그 helper를 가져오지 않고 독립 구현으로 저장된 행의 일관성을 검사한다. 기존 파일을 바꾸거나 SHA 검사를 해제하지 않는다.

업로드 전체 행·HTML 대조, 거부 유지·기한 잔여·맥락 경계·엄격한 50ms 초과 경계·부호 있는 CPU 관측, 변경된 QoS/시간/요약/clock/보호/출력 판정 거부, 실제 소규모 기준의 불완전 만료 trace 및 기준 SHA 검사 등 회귀 30개가 통과했다. Python 3.10 문법과 설치 원문 일치·백업·Bash 문법·출력 보류가 있는 완료 기준 선택도 검증했다. 소규모 클라우드 D44는 BEST_EFFORT 5개 거부 기록을 그대로 분석했고 사용자 결과와 섞어 해석하지 않는다.

사용자 데이터 분석: `/workspace/artifacts/d45_uploaded_D44_analysis`.
최종 소규모 기준 분석: `/workspace/artifacts/d45_fusion_clock_qos_audit_final`.
회귀 기록: `/workspace/artifacts/d45_fusion_clock_qos_audit_tests`.
설치·실행 블록: `/workspace/artifacts/install_fusion_clock_qos_audit_local.sh`, `/workspace/artifacts/run_fusion_clock_qos_audit_local.sh`.

## 노트북 D45 완료 확인

사용자 `clock_qos_audit_le2tmo1i`의 HTML과 summary에서 완료를 확인했다. 업로드된 D44 전체 1,884행을 재분석해 D45 요약 모든 필드와 HTML 바이트를 대조했고 정확히 일치했다. 기록된 123개 입력 해시 연결도 원래 D44 연결에 D44 summary와 감사 도구를 추가한 것과 일치한다. 클라우드에서 원래 노트북 경로 123개를 독립적으로 다시 해시한 것은 아니다. 사용자 CSV/queue_context 파일은 첨부되지 않았으며 1,764행/340맥락 수는 원본으로부터 재구성한 값이다.

BEST_EFFORT 882/882·초과 103개, RELIABLE 880/882·COMPUTE_DEADLINE 2개·초과 237개를 유지한다. 두 방식 모두 NOT_READY다. 저장 결과 감사 완료와 전체 20Hz READY를 구분한다. [사용자 결과 기록](results/day45_fusion_clock_qos_audit_user_report.json)에 첨부 파일 해시와 재검증 범위를 보존했다. 다음은 [D46 제공자 결합 검사](p0_context_trial_notes.md)다.
