# Final closeout V2 — 2026-12-09

배포 기준: release_summary.json, release_checks/validation.json, release_checks/scope_audit.json.
로컬 기능/평가 574건, 합성 ROS 34경우 통과. CARLA 실행 없음.
checks/와 frozen_checks/는 직전 단계 기록이며 최종 결과는 release_checks/를 따른다.
original_sensor_replay/는 원본 S3 830틱을 최신 LiDAR 노드에 재생한 결과다. 전체 파이프라인 또는 새 차량 궤적 성공을 뜻하지 않는다.
원본 bag에는 /map/static_obstacles가 없어 original_map_geometry_audit.json의 지도 비교는0건이다. 추정값을 생성하지 않았다. 지도 참조 추출기는 실제 ROS CDR fixture로 별도 검사했다.
plan_audit.json은 smoke16/comparison48/grid90/creep51의 명령 구성 확인이며 주행 결과가 아니다.
설치/전달은 docs/final_handoff_20261209.md, 요청별 구현은 docs/final_scope_closure_20261209.md를 따른다.
별도 폴더 새 설치/8패키지 빌드/전체 재검증 결과는 패키지 자체의 해시가 필요하므로 저장소 밖 pp_notes/final_closeout_v2_20261209/package_verification/verification.json에 보관한다.
