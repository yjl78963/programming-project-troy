# S3 감속 및 크리프 원본 분석

새 CARLA 주행을 실행하지 않았다. 11월 원본의 cb1·제어 taper·크리프 없음 자료를 읽어 분석 도구를 검증했다.

- cb1/motion.json: 접근 emergency12틱, 크리프 보간20.592초, 저속 진입25회.
- taper/motion.json: 접근 emergency13틱, 크리프 보간10.671초, 저속 진입0회.
- taper/comparison.json: 기술 통계 차이만 제공하며 같은 조건 검증·인과 개선·시나리오 PASS를 선언하지 않는다.
- no_creep/motion.json: 크리프 종료 gate 미통과. 통과시간을 null로 유지.
- s3_motion_comparison.png 및 .sources.json: 실제 기록 속도와 envelope emergency 위치를 표시한 그래프와 입력 해시.
- validation.json, s3_tests.log, capture_regression.log: 순수 분석12개와 수집기18개 회귀, 구문·소스·입력 해시.

옛 CSV에는 개별 시각/accel이 없어 명시한0.05초/틱과 선형 보간을 사용한다. 범퍼 여유·충돌 없음·완주·전체 처리시간·가림 없는 기준 대비20% 목표는 이 분석에서 확정하지 않는다.

상세 재현 명령: ../../docs/s3_motion_audit_20261209.md.
