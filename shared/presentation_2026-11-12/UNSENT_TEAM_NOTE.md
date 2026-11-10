# 팀원 전달 초안 — 미발송

발표 전 A(Supervisor 일시 응답 누락 영구 latch 완화)를 4bd1995로 준비했고 사용자 노트북에서 ROS 20개 PASS를 수신했습니다. HTML·JSON과 소스 20개 해시를 확인했으며 실제 AEB/Health/Zone/Supervisor 연결의 첫 관측 보류 → TTC 급정지 유지 → 정상 응답 복귀도 통과했습니다. 실제 Fusion/C3/CARLA 회귀는 아직 별도입니다.

기존 통합 환경에서 전달 폴더의 INSTALL_AND_CHECK.sh를 적용한 뒤, 먼저 S3 proposed를 기존 전체 명령의 나머지 조건은 유지하고 response_grace:=true로 실행 부탁드립니다. 별도 터미널에서 RECORD_DIAGNOSTICS.sh로 새 grace 상태를 함께 수집할 수 있습니다. 이후 S2 4.5m·14m와 기준 A를 같은 conf 0.7/0.1배속 조건으로 비교합니다. 설치/기록 절차와 판정 기준은 README.md, 결과 표는 RESULTS.csv에 있습니다.

누락 틱의 목표 0/emergency=true는 유지하고 10틱까지 일시 정지, 11번째 또는 sim 시간 한계 초과면 latch합니다. 정상 응답으로 복귀해도 TTC 급정지이면 계속 멈춥니다. 이전 S2의 INPUT_MISSING 정지를 보행자 양보 성공으로 기록하지 않으며, AEB 14m 충돌·B/C 해결도 별도 실제 결과로 판단합니다. 가능하면 11/11 오전 첫 S3 결과를 확인하고 싶습니다.

이 파일은 사용자가 전달할 수 있도록 저장한 초안이며 PR 댓글/메시지로 게시하지 않았습니다.
