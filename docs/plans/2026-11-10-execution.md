# 2026-11-10 저녁 작업 — 최신 PR 요청 반영

control은 bf12c9e(controller.py의 속도 상한 여유 수정)로 바뀌었고, 팀원이 11개 실제 결과와 발표 전 새 요청4개를 올렸다. 네 보호 제공자/launch 파일은 그대로다. 새 순서는 크리프 → LiDAR 후보 → 최신 버전/발표 정리 → AEB 제동 자세 확인이다.

[최신 공유 자료](../../shared/presentation_2026-11-12/README.md), [남은 일](../../shared/presentation_2026-11-12/REMAINING_WORK.md), [11개 보고 결과](../../shared/presentation_2026-11-12/REPORTED_RESULTS_20261110_CAP.csv)를 따른다. 이전 “추가 구현 없음/결과 미수신” 단계는 이 문서로 대체한다.

새 trial **37bd81f**에서 순수34개·ROS16개, 기존48개 회귀, launch27개 및 설치기7+6개를 통과했다. 실제 크리프/센서의 S3 통과나 1m 후보 오차는 아직 미확인이다. 팀원의 기존 통합 환경에 새 추가 설치 후 **OCCLUSION_TRIAL_CHECK_PASS**를 확인하고 지도+크리프 S3→S2, 이후 LiDAR 비교를 진행한다.

사용자 노트북의 기존 Supervisor ROS20/CUDA 준비는 완료했다. 노트북 CARLA 설치나 기존 검사의 반복을 새 선행 조건으로 추가하지 않는다. 실제 AEB tilt 원인은 원본이 필요하며 읽기 전용 분석기를 준비했다. D/E2/G/B/C는 발표 뒤 요청이다.
