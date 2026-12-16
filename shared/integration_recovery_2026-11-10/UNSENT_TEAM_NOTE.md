# 팀원 전달 문안 — 저장용, 미발송

댓글 6767739105의 1·4b·2·4a·3 대응 시험을 준비했습니다. 고정 실행 소스는 490797adc00d41da5b64b7ca03b48ee6fe35d556입니다.

새 공유 폴더의 INSTALL_AND_CHECK.sh를 기존 ~/pp_integ에서 실행해 INTEGRATION_RECOVERY_CHECK_PASS를 확인해주세요. 검사 후 기존 전체 명령의 조건을 유지하고 integration_recovery:=true를 추가합니다. response_grace:=true와 함께 사용합니다.

- 음수 속도 허용을 Supervisor/Risk/AEB 모두 .2로 맞추고, AEB max_tilt만 .05로 선택합니다.
- LiDAR는 뒷면 폭 기준, 종방향 2m 연결, 최소 길이 6m, 가까운 끝 정지 판정과 확정 전 ZoneInfo를 포함합니다.
- Fusion은 위치 확인 실패 박스만 분리하고, 직전 위치를 유일하게 연결할 수 있으면 속도0·불확실 품질로 발행합니다. 기존 Object 형식은 유지하고 객체별 상태는 fusion_status에 추가합니다.
- 불확실 객체에 AEB가 명시적 정지 요청을 내므로 응답 누락과 구분합니다. 이전 위치 없는 박스는 제외하며, 빈 장면 확정과는 진단상 구분합니다.

S3 proposed/lidar → S2 14m AEB/map → proposed 및 R1/R2 순으로 결과를 보고 싶습니다. CSV·진단 bag·전체 명령·설치 명세를 같이 보존해주세요. 기존 37bd81f 영상과 새 결과는 버전을 구분해 기록합니다.

현재 검증은 순수26+ROS14=40개와 기존 회귀, launch/설치기 보호 검사입니다. 실제 CARLA 결과는 아직 확인하지 않았습니다. 원본 공유 경로와 보고해준 Fusion9틱/tilt2틱 분석은 출처를 명시해 반영했고, tilt만의 문제로 설명하지 않겠습니다.
