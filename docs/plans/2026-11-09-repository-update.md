# 저장소 재조회와 작업 반영 — 2026-11-09 KST

**11/10 저녁 대체 기록:** control bf12c9e와 11개 결과 및 크리프/LiDAR 새 요청을 반영했다. 아래는 이전 중간 기록이며 [최신 작업 카드](2026-11-10-execution.md)를 따른다.

**후속 11/10 00:49 KST 조회:** 직전 반영 이후 새 팀 커밋·댓글·리뷰는 없다. [오늘 실행 카드](2026-11-10-execution.md)에 검증 커밋과 진행 순서를 고정했다.

[PR #3 최신 실험 댓글](https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6741816946)은 11/09 22:56 KST 갱신됐다. 이번 조회의 일반 댓글은 4개다. 원문과 control 비교 결과는 로컬 artifacts/aeb_gpu_environment_user_verified_20261109에 보존했다. 댓글은 외부 실험 보고이며 CSV/영상 독립 감사와 구분한다.

control HEAD **622932216002fd72b6b7cc7a9f5217ecc86e65bb**는 검증 기준 f0494ebe 이후 다음만 바뀌었다.

- S1 학교구역 진입/이탈 시나리오 추가(ba12bd6d), fixed_slow 완주용 max_ticks 2400(3af28d94).
- S3 보행자 없는 가림 시나리오 추가(06194730).
- S2 횡단 trigger 14m 변형 추가(62293221).

제공자/메시지/integ.launch 변경은 없다. launch 원문 SHA 9487a1e5…를 유지하므로 새 wrapper도 기존 고정 검증을 유지한다. control 전체 병합이나 인터페이스 재빌드를 하지 않는다. PR #3은 열려 있으며 main 병합은 완료되지 않았다.

최신 실험은 AEB yaw 수정 후 출발 성공을 확인했다. 새 최우선은 첫 관측 응답 누락이 제안 방식과 배경 오검출 시험을 영구 정지시키는 문제(A)다. 기존 S2 제안 방식의 정지를 PEDESTRIAN_YIELD 성능으로 해석한 문구를 정정했다. S1 학교구역 완주는 별도 보고다. S2 14m 기준 A는 충돌 보고가 있어 AEB 완성/충돌 회피 성공으로 기록하지 않는다.

발표 전에는 A만 준비한다. **11/11 오전 가능하면** opt-in Supervisor 합성/연결 검사 뒤 S2/S3 동일 조건 재시험, 11/12 통합 전 실제 원인 대조가 남는다. B(관측 중 양보 해제)와 C(곡선 모델)는 11/13 이후 요청이다. 노트북 GPU 환경은 사용자 결과를 정상 확인했으며 CARLA 서버 준비기는 후순위 저장본이다.

[구현·실행 카드](../supervisor_response_grace_notes.md), [최신 순서](2026-11-09-priority.md), [미발송 답변](../drafts/2026-11-09-presentation-reply.md). 팀원에게 댓글/메시지를 자동 발송하지 않는다.
