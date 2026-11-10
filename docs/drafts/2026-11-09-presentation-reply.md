# PR #3 답변 초안 — 미발송, 2026-11-09 KST

**11/10 저녁:** [최신 미발송 초안](../../shared/presentation_2026-11-12/UNSENT_TEAM_NOTE.md)으로 대체했다. 아래는 이전 전달 기록이며 새 요청의 실제 크리프/센서 결과는 아직 대기다.

**11/10 갱신:** 사용자 노트북 ROS 20/20와 HTML/JSON·소스 해시 검증을 완료했다. 팀원이 기존 통합 환경에서 실행하는 것으로 확인했으며 [최신 전달 초안](../handoffs/response_grace_2026-11-10/UNSENT_TEAM_NOTE.md)과 설치·관측·S3 우선 비교표를 저장했다. 아래는 기존 설명이며 실제 CARLA 새 결과는 아직 미수신이다.

11/09 22:56 KST 실험 보고를 반영했습니다. AEB yaw 수정 후 실제 출발 성공과 S1 학교구역 완주는 팀원 보고로 기록하고, S2 제안 방식 정지가 첫 관측 INPUT_MISSING latch였다는 정정을 반영했습니다. 원시 CSV/영상은 아직 직접 감사하지 않았습니다.

발표 전에는 요청 A를 우선 준비했습니다. 새 ResponseGraceSupervisor를 명시적으로 선택하면 선택 방식의 risk/AEB만 없는 틱에 목표 0/emergency=true를 유지하면서 연속 10틱까지 일시 정지합니다. 11번째 또는 sim 0.5초 한계 초과면 latch하고, 신선한 다음 틱 응답은 그 응답의 판단을 따릅니다. TTC 급정지 응답이면 계속 급정지합니다. 동일 틱 늦은 응답이나 reset으로 카운터를 지우지 않습니다. health/zone 누락, 명시적 고장/estop, 잘못된 header·시각·실제 역주행은 기존 엄격한 정지 규칙을 유지합니다. 콜백 도착 순서 차이를 타임아웃으로 확정하지 않습니다.

기본 Supervisor/상태 머신/메시지 합의는 바꾸지 않고, p0_trial:=true response_grace:=true로 별도 시험합니다. 로컬 CPU ROS 검사 뒤 기존 통합 작업본에 추가 설치할 수 있습니다. 실행·진단·회귀 기준은 ../supervisor_response_grace_notes.md입니다. 합성 PASS를 실제 Fusion/C3/CARLA 정지/재출발 완료로 기록하지 않겠습니다.

가능하면 11/11 오전 S2 4.5m/14m와 S3 conf 0.7/0.1배속의 변경 전후를 비교하고, INPUT_MISSING_GRACE → RESPONSE_RECOVERED와 실제 PEDESTRIAN_YIELD/AEB_TTC 원인을 대조해야 합니다. AEB 14m 충돌과 지속 관측된 아이의 양보 유지가 이 패치만으로 해결됐다고 주장하지 않겠습니다. B/C는 요청대로 11/13 이후로 두고 노트북 CARLA 설치는 후순위로 저장했습니다.

이 문서는 저장용 초안이며 PR 댓글로 게시하지 않았습니다.
