# AEB audit 원본 확보·재생 후속 — 11/12

**원본/새 녹화 수신 대기. 11/10 audit 판정은 갱신하지 않았다.**

같은 브랜치 `fix/recorded-replay-20261112`에서 이어 작업했다. 출발 커밋은 `fe5c7f71044b6075a42b0c3632b164a4b0fbe182`이며 기존 LiDAR 세 기록·11/11 AEB 결과 파일 42개는 바이트 그대로 보존했다. 수정 판단 노드도 그대로다. [보존 해시](preserved_previous_results.json) / [기존 결과](../recorded_replay_20261112/README.md).

공유 Drive를 작업 시작·종료 전에 다시 조회했다. 65개, 8,009,382,513 byte이며 새 파일·변경 파일 0개다. 최초 조회의 65개 MD5를 로컬과 비교해 모두 일치했고 마지막 조회도 같은 원격 해시다. [조회 근거](remote_inventory.json). 현재 공유 자료에 동일 실행 원본이 추가되지 않았다. 원래 녹화 PC의 보관 여부는 확인받지 못했다.

| 검사 | 실제 범위 | 결과 |
|---|---|---|
| 11/10 audit | 511 ego 틱 입력 조사, 273054–273070 지정 | **판정 불가 유지**: 점군·근거 있는 정적 문맥 없음. [CSV](audit_pending/ticks.csv), [요약](audit_pending/summary.json) |
| 기존 11/11 AEB 재생 회귀 | 원본 443틱 전체, 1008255–1008270 | **통과**: 빈 목록 0, 미발행 10틱 모두 제동, 전체 제동 유지·정지 조건 해제 확인. [CSV](latest_aeb_regression/ticks.csv), [요약](latest_aeb_regression/summary.json) |
| 실제 11/11 CDR 분할 연결 회귀 | 같은 443틱을 읽기 전용으로 복제·분할 후 연결 | **통과**: ego 443개 일치, 실제 센서 메시지 887개 연결, 같은 빈 목록/제동 판정. [CSV](split_transport_regression/ticks.csv), [요약](split_transport_regression/summary.json), [틱·시각 연결 원장](split_transport_regression/sensor_alignment.json) |
| 새 CARLA AEB14 | 실행하지 못함 | **녹화 대기**. 준비 ID/시각은 실제 실행 ID/녹화 시각이 아니다. [준비 계획](recording_plan/capture_manifest.json) |

두 통과 행은 **같은 기존 11/11 실제 기록의 회귀**이며 새 CARLA 실행도, 11/10 과거 구간의 검증도 아니다. 분할한 SQLite 입력은 원래 CDR·header stamp를 바꾸지 않았고 Git에 넣지 않았다. [원본 MCAP와 파생 입력 해시](split_transport_regression/input_derivation.json).

11/11 AEB의 최초 제동 1008255, TTC hold 시작 1008258, 해제 1008367 / STOPPED / 0.0776129068 m/s다. 가시 검사 구간 1008261–1008270의 미발행은 개수 공란과 not_emitted로 기록하며 빈 목록 0과 구분한다. SAFE_TTC_3 해제가 있으면 유효한 TTC>1.5 s의 연속 3틱도 별도로 검사한다. --require-stop은 이번 정지까지 유지 기준을 추가한다. 스쿨존 초과는 해당 원본 기록에서 0틱이다.

도구 변경: --sensor-bag는 각 틱·stamp·모든 decoded ego 필드가 일치하는 실제 센서 데이터만 연결한다. CDR padding 차이만으로 거부하지 않으며 원래 센서 bytes는 그대로 보존한다. 중복 센서는 구분하고 충돌·다른 실행은 거부한다. --sensor-evidence는 bag 해시·당시 parameter dump·별도 같은 실행 근거 파일·설정 Git 커밋이 맞을 때만 정적 TF/CameraInfo를 복원한다. 현재 audit에 대해 이런 근거를 만들거나 적용하지 않았다([상태](sensor_context_status.json)). --capture-manifest는 새 실행의 ID·녹화 시각·control/trial 커밋을 bag 해시에 연결한다. --visible-window는 단일 아이 GT 가시 구간을 평가용으로만 정하고 GT를 판단 노드 입력으로 보내지 않는다.

필요한 실제 구독은 ROS 노드를 생성해 확인했다([목록](checks/live_subscriptions.json)). 준비 recorder는 카메라 영상·CameraInfo·LiDAR·TF·detections·ego·map/route·map/zones를 모두 기록하고 map/static_obstacles·zone_info·진단·제어·가시 구간 GT도 남긴다. control c322bd0의 C3/bridge 제공자 43개와 trial fe5의 수정 노드를 결합한 별도 작업본에서 설치기 검사·8패키지 빌드·launch 인자 조회가 통과했다. 현재 Cloud에는 CARLA 서버/클라이언트·GPU·원래 PC 접속 정보가 없어 주행을 실행하지 못했다([환경 확인](runtime_capabilities.json)).

**김재원에게 전달할 문구와 정확한 준비·녹화·재생 명령:** [원본 확보/재녹화 요청](../../docs/aeb_audit_original_request_20261112.md). 김재원에게 별도 DM/메일은 발송하지 않았다. 같은 실행 원본을 받으면 273054–273070을, 원본이 없다고 확인되어 새 bag을 받으면 새 ID/가시 구간을 검사한다. 원본 없이 과거 판정을 통과로 바꾸지 않는다.

근거·입력 연결 검사 16개 통과([로그](checks/sensor_input_checks.log)). 결과 커밋은 `git log -1 --format=%H -- results/aeb_audit_followup_20261112`로 확인하며 [소스 해시](source_manifest.json)를 함께 보존했다. 사용자 승인에 따라 이 커밋 이후 PR #3의 feat/yongjae-prototype-checkpoint 브랜치에 푸시하고 결과 코멘트를 등록한다. 실제 커밋/코멘트 링크는 게시 후 보고한다.
