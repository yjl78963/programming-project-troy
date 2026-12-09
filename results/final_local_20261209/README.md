# 최종 로컬 준비 검증 — 2026-12-09

기준: 현재 작업본의 소스 해시와 src/pp_bringup/config/final_validation_runtime.json. summary.json과 frozen_checks/validation.json을 기준으로 본다.

- 단위/직렬화/평가 회귀551개, 합성 ROS13건 PASS.
- C 확장/NumPy 경로 투영의 연산·동률·끝점·비연속 buffer·잘못된 입력 검사 PASS.
- 원본 S3 전체830틱을 순서대로 적용한 결과가 변경 전과 모두 일치했다. full_native_equivalence.json 참조. 이 프로파일의 현재 버전은 cProfile이 켜져 있으므로 reference/current wall 수치를 속도 향상 비교로 쓰지 않는다.
- 별도 ROS 원본 재생: 실제 입력 주기 평균50.107ms, LiDAR 계산 최대44.774ms/p9526.918ms, 초과0. 발행 최대31.111ms. 실제 CARLA 운동·검출/판단 전체 처리량 시험은 아니다.
- 이전 NumPy50ms 스케줄 재생의 계산6틱 초과/최대68.801ms도 보존했다. 서로 다른 관측 실행이며 외부 호스트 부하를 통제한 인과 실험으로 주장하지 않는다.
- smoke16회, comparison48회, grid90회 계획의 명령·경로·차로 조건 확인. 실제 CARLA 실행 없음.
- 과거 F1 원본294틱은 Health/MRM/제동 명령 근거가 없어 성공 판정을 생성하지 않았다. 당시 소스 revision도 독립 확인하지 않았다.
- 학교구역/감속/정지 여유/S3비교/F1반응/검출 재현율/관측 반응 도구를 연결했다. 누락·미완주·다른 조건을 합격으로 바꾸지 않는다.

최신 CARLA 시나리오 성공·충돌/정지 여유·전체20Hz·최종 영상은 팀원 수집 이후 확인한다. 최종 안내는 docs/final_handoff_20261209.md다. 실패했던 checks/와 중간 재생 결과는 이전 검증 기록이며 frozen_checks/와 최신summary를 우선한다.
