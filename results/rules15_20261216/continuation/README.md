# PR8 단계별 검증 영수증

최신 정책 소스는13166a5. 최종 자료는 **holdfix_all_receipts.json**, holdfix_source_comparisons.json, holdfix_eight_response_ticks.json, holdfix_timing_comparison.json, holdfix_runtime_*.json, holdfix_original_copy_provenance.json이다. 모든8종 모듈 바이트를 현재 소스와 대조했다. 상세 해석은 docs/rules15_continuation_closeout_20261216.md를 따른다.

required_final_receipts.json 및 접두어 없는 runtime_*.json은 **수정 전6c 단계**다. 이 단계 kids에는8틱 응답 누락이 있었으며 최신 테스트로 부르지 않는다. partial_final_receipts/s2_stream/s2_receipts/validation*.json 등도 파일별 당시 소스 영수증으로 보존했다. 기존 결과를 덮어쓰지 않았다.

최신은 S2 조건부 요청만 일부 개선됐고 버스a/b·S6·kids 이동0이다. 누락8틱은 복구됐지만 장기 정지 해결·원본조건 gate·새 CARLA 합격이 아니다. closed-loop0회/시나리오 판정null/Draft 유지. script exit0은 수집·정리 완료 의미다.
