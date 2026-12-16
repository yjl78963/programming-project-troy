# 12/16 SSD 원본 재생 재개

19시 이전 재개. 현재 작업본 `/home/jaey/programming-project-troy-object-replay-20261216`, 브랜치 `feat/yongjae-object-evidence-20261216`, 시작 HEAD `6f516a1`. 기존 PR #8 후속이며 PR #6 시험본은 `ed14cd6`, 분석기 후속은 `fa05b89`. 기존 다른 작업본은 보존했다. AGENTS.md는 숨김 파일 포함 검색에서도 없었다. 사용자 제공 협업 규칙과 README/합의서를 적용한다. main/force push/자동 병합/팀원 메시지 없음.

## 확인과 완료

- `lsblk`와 `findmnt`로 exFAT `PP_BAGS`, `/dev/sda1`, `/media/jaey/PP_BAGS` 확인. 실제 마운트 옵션은 **ro**다. 원본 전체 복사/업로드 없이 해당 위치에서 읽는다. Linux 작업 공간은 약101GiB 여유다.
- rules13/15 14개 bag metadata에 clock/ego/RGB/CameraInfo/LiDAR/TF/C3 검출/route/zones가 있다. `/perception/rule_detections`는 모두 없다. 전체 규칙 입력을 보존한 것으로 가장하지 않는다.
- SSD C3 SHA `ef2e6fe4712e7d8cf3b3f1d1a02fc4f1e477845d972452670aecbb89aed98c41`, rules13/15 capture와 일치. rule 모델 SHA `0116f2280ffc79fb9550bf7d293dede2072322e54ec17a71dff86220efd1fad6`. C3 conf .7/half false, 저장 실행 배속 .1. recorded detections 재사용이며 재추론 아님.
- 제공 audit 5케이스 SVG/CSV/JSON 수신·대표 RGB 시각 확인. S2의 실제 사람과 버스 경계의 반복 검출을 구분했다. 표본 audit 완료는 경로 밖/시나리오 합격이 아니다.
- 현재 수정 브랜치 8패키지 Humble/Python3.10 빌드 35.2초 성공. PR #8의 과거 Python3.12/ROS 부재 기록을 이번 환경 결과로 대체하지 않고 구분한다.
- PR #8 최초 S2 원본 1,200틱 실제 5노드 재입력 완료. 정지 구간767틱 이동 요청0, 연속0요청38.30000057초, 응답누락0, Supervisor READY. p95 79.032ms. 선언 프로필/고정 ego/규칙 끔의 제한된 시험이며 실패다.
- 재생기 수정: stamp 반올림에서도 실제1초 연속 구간을 확인, Header 없는 estop/reset CDR의 log 순서 보존, hash-bound 입력 인덱스를 읽기 전용 재사용, held/해제 근거와 객체 품질 추가 기록. 온라인 안전 조건 완화 없음.

## 실행 중 / 미완료

- `scripts/run_uncertainty_originals.py`로 rules15의 S6→S2 끔/켬→버스 a/b→lap_kids→lap_props 전체 prefix를 재생 중. 수정본과 `ed14cd6`은 같은 원본·프로필·CDR 인덱스로 비교. S6는 `7da9a8a`도 추가 비교한다.
- 실행 도구 세션이 끊겨도 결과는 `/home/jaey/pp_notes/rules15_object_replay_20261216/matched_01/`와 상위 `matched_01.log`에 보존된다. `batch.json`에는 완료한 case만 기록된다. 미완료 항목은 성공으로 표시하지 않는다.
- 전체 rule 재계산은 기록 입력 부재로 차단. rule 켬 사례는 명시적 `--base-risk-only` 별도 진단이며 전체 규칙/3초 정지 회귀 합격이 아니다.
- 모든 실제 B metric 계약은 여전히 미확보다. C를 시간/비율로 삭제하지 않는다. 최초 S2 원본에서는 PR #8도 해결하지 못했다. 원본에서 이동 요청을 확인하지 못한 상태에서 연구실 통과본으로 보내지 않는다.
- CARLA 서버/설치 없음, Docker CLI 없음, NVIDIA 드라이버 통신 실패. 새 CARLA 0회. quickcheck와 cleanup은 내용을 읽기만 했다. cleanup은 모든 차량/보행자를 삭제하고 quickcheck는 서버를 강제 종료하므로 이 노트북에서 실행하지 않았다.
- pp_share 업로드는 이전 자동 심사 거부/공개 권한 보류 기록을 유지한다. 재시도하지 않았다. 대형 새 로그는 Linux에 보존하고 소형 요약을 비공개 GitHub에 게시할 예정이다.

## 재개 첫 명령

```bash
cd /home/jaey/programming-project-troy-object-replay-20261216
git status --short --branch
tail -n 20 /home/jaey/pp_notes/rules15_object_replay_20261216/matched_01.log
cat /home/jaey/pp_notes/rules15_object_replay_20261216/matched_01/batch.json
```

먼저 기존 실행이 진행 중인지 확인하고 같은 출력에 재실행하지 않는다. 완료 뒤 같은 입력 S6 비교와 케이스별 요청/정지/held/지연을 요약하고, 필요 검증·문서·관련 변경만 커밋·일반 push·PR8 갱신한다. 원격 SHA=로컬 HEAD를 확인한다. 실제 재출발/완주/충돌 기준은 새 CARLA가 필요하며 미실행을 유지한다.

## 19:30 이후 체크포인트

- 도구/완료 검사 커밋 `30c031ab90bb66b0f26b5ac18fb980ea88a4465c` 일반 push, 실제 ls-remote SHA 일치 확인. PR8 Draft 갱신 완료. 작업본 clean 확인.
- 최종 Humble 검사 Python558건 + 규칙 core25 PASS. 합성 ROS 기본/규칙 각18 및 부분 pipeline spread/truncated_rule 각16틱 PASS. 소형 결과는 `results/rules15_20261216/ssd_replay`다.
- rules15 S6의 수정본/PR6/PR5 각각3535틱 재생 완료, 전부 offline gate 실패. PR5/PR6 Fusion 사유 차이0틱, 속도/target 차이1틱은 초기화 tick212723(s=0)에 있다. 실패 구간 전체 정책 회귀 판정과 초기화 순서 차이는 분리한다. 전체 rule 재계산은 여전히 미실행이다.
- 원본 S6 최초 실패213306은13×29px 박스, 지지 깊이28.4196m/조건부 지면 광선33.8334m(잔차5.4138m). 근거리 도로점 z 중앙값 .004704m. 평가기록 ground_truth_json은 빈 배열이고 RGB는 도로변 작은 구조물 부근이다. 이는 평가/원인 분석이며 온라인 제외 근거로 사용하지 않았다.
- 기존 배치 세션58064가 후속 S2→버스→아이→소품 재생을 계속한다. `matched_01.log`, case별 summary와 `batch.json`을 먼저 확인한다. 중복 실행 금지.

## 최종 재생 체크포인트 (20:30 이후)

기존 세션58064는 종료했다. rules15 필수 실패6종은 수정본/PR6 모두 원본 재생 완료하였고 수정본 이동요청0으로 실패다. lap_props 수정본1904틱 완료, PR6는1904틱 입력 후 최종 원본 hash 확인 중 경로 소실로 실패했다. rules13 추가 비교는 노드 실행 전 원본 접근 실패/errno5로 중단했다. 01/02/03 출력은 모두 보존한다. 예약 실행 실패 원인은 대기 timeout이 아니라 SSD 원본 경로 소실이었다. 이후 재시도03에서 errno5를 확인했다. 현재 재생 잔여 프로세스 없음.

추가 통계 수정: 1표본 p50/p95가0이 되던 경계 오류를 수정하고 재생기14검사 PASS. 기존 raw JSON은 보존하고 original_results.json에 그 singleton 오류를 명시했다. 노드 소스는 바뀌지 않았고 모든 수정본 재생의 소스 해시가 최종 노드 소스와 같음을 확인했다.

다음 첫 명령: `lsblk -o NAME,SIZE,FSTYPE,LABEL,MOUNTPOINTS`로 SSD를 확인한다. errno5가 해결되기 전 대형 읽기를 반복하지 않는다. SSD 재연결/읽기 안정성 확인 뒤 새 output 경로에서 rules13 S6와 lap_props의 미완료 비교만 재개한다. 원래6종 장기정지를 해결하려면 C 해제의 검증된 위치/대응·통로 관측 근거 구현이 필요하다. 전체 rule 입력 보강·새 CARLA·50ms 목표는 여전히 미검증이다. 상세 명령과 각 phase의 input_plan은 Linux 결과 경로에 있다.


## 21:30 재개 체크포인트 — PR8 정책 보완 중

- 실제 HEAD bb59e7816f16e5f54d43e0de354d5ce552f196b0, 브랜치 feat/yongjae-object-evidence-20261216. 이전 커밋 보존, 새 정책은 아직 미커밋이다.
- 사용자 포트 변경 완료 응답 후 ro SSD에서 4KiB/4MiB/64MiB 시작·중간·끝 샘플과 S2 off 전체 3,915,382,404바이트 복사를 완료했다. source stream/local rehash/capture SHA가 모두 8773dc598bd47d6fd7cbf4c72133daf76b1c1b66157436d24e1a476f7916e596. 이 시간대 새 USB/reset/I/O 오류 없음. 전체 SSD 안정성 보증은 아님.
- 결과 루트 `/home/jaey/pp_notes/rules15_policy_resume_20261216`, `ssd_probe.json`, `local_s2_norule/copy_provenance.json`. 원본은 변경하지 않았다.
- 현재 지지점의 유일·연속 연관과 마지막 신뢰 발 위치의 몸통 오프셋으로 동일 ID를 계속 측정하는 실험 정책을 추가했다. 잘린 박스 끝을 발로 사용하지 않는다. wire 품질은0이며 opted-in Risk만 fresh status의 측정 품질과1.1m 모델 여유를 해석한다. 미관측/중복연관/지면 부족/새 위험은 계속 정지. 전반 B metric 계약은 여전히 없음.
- 첫 수정 s2_trial_01은 이동0으로 실패. 지지점 미분 속도 부호 노이즈가 기존1초 해제 streak를 반복 초기화함을 확인했다. 현재 반대편 지지 궤적의 공간 범위와 기존 예측/접근 보호를 함께 확인하는 보완 후 s2_trial_02 완료: 1200틱, 정지 평가767틱 중 이동요청716, 최초 평가 경계+.400000005s, 최대0.5m/s, 연속0요청 최장.350000005s, 마지막1초 이동 유지, 누락0, READY. **선언 프로필 때문에 offline gate false/exit2이며 실제 재출발·완주 합격 아님.** 지연 mean94.15/p50 91.03/p95 123.98/max167.41ms, 50ms 미달.
- checks_04: Python582 + rule25 PASS. 현재 실험 기능은 기본 false. 다음은 기능 true ROS 보호 통합검사 후 S2 on부터 나머지 원본 재생. 과거6종 실패 baseline은 반복하지 않는다.
- 다음 첫 명령: `ps -u jaey -o pid,etime,args | rg 'replay_uncertain|run_continuation|check_hold_pipeline'` 후 새 실행 로그 확인. 완료된 session92246은 exit2(선언 프로필 gate), 취소 아님. 새 재생은 반드시 새 출력 경로 사용.
- CARLA/전체 rule 미검증 유지. 23:30 이전 검증 결과만 커밋·일반 push·PR8 Draft에 반영한다.


### 21:35 후속 실행

- 실행 세션57523 / PID71536은 `scripts/run_continuation_originals.py` expanded_02 순차 배치다. S2 on 완료504/556 이동요청, 마지막1초 연속 이동 false. 버스 a→b→S6→kids 진행 중. `/home/jaey/pp_notes/rules15_policy_resume_20261216/expanded_02.log`, `expanded_02/batch.json` 먼저 확인. 같은 배치 중복 실행 금지.
- 기능 true 합성 실제 ROS 기본/truncated 및 rule/spread 각16틱 PASS. 처음 fixture startup은 Fusion 생성 전 새 status가 없어 timeout이었으며 실제 기능 시험 전에 합성 warmup을 분리한02 결과만 PASS다. 원본 노드 변경 아님.
- 새 YAML을 기존 원본 audit 설정에 넣으면 PINNED_CONFIG_HASH_MISMATCH가 검출되어 별도 `src/pp_bringup/config/lidar_continuation.yaml`로 분리했다. 원본 pin/판정 기준은 변경하지 않았다. checks_final_02 Python589+rule25 PASS. session77675는 기본·규칙 legacy ROS18틱씩 추가 검사 중이다.
- 최신 정책/설정 근거·한계·실행 안내는 docs/rules15_lidar_continuation_20261216.md. 기본 false이며 원본 조건 검증 gate/실주행 합격이 아니다. S2 on 일부 정지 요청은 현재 접근/진입 보호에 따른 것이므로 통과를 위해 삭제하지 않는다.
- 다음은 expanded_02 완료 확인 후 rules13 S6와 lap_props 미완료 비교. `--comparison-source`에는 각각 실제 기존 worktree 경로를 지정한다. 원본 복사/해시 및 새 노드 실행만 새 경로에서 수행한다. 23:30 전 검증 결과 제출본 커밋·일반 push·PR8 Draft 갱신.


### 제출용 1차 확보 (21:40 이후)

- 검증된 현재 노드 변경과 S2 두 사례·최종589+25 검사·ROS 보호 영수증을 우선 커밋/일반 push한다. 실험 기본 false, PR8 Draft 유지. 나머지 재생 중이며 완료로 기록하지 않는다.
- 세션39416은 PID71536의 종료와 expanded_02.collection_complete를 확인한 뒤 rules13 S6(modified/PR5), lap_props(modified/PR6)를 같은 domain124에서 순차 실행하는 대기 명령이다. 원본 동시 읽기·중복 실행을 막는다. `/home/jaey/pp_notes/rules15_policy_resume_20261216/rules13_s6_01.log`, `lap_props_01.log`, 각 batch.json을 확인한다. 선행 실패 시 자동 후속 실행하지 않는다.
- 다음 첫 명령: `tail -n 3 /home/jaey/pp_notes/rules15_policy_resume_20261216/expanded_02.log` 및 `ps -eo user,pid,etime,args | rg '[r]un_continuation|[r]eplay_uncertain'`. sandbox 내부 ps는 외부 실행을 못 볼 수 있어 실제 실행 환경에서 확인한다.
- 버스 a 첫 불확실 tick109250(s276.2004)의17×53px person/conf.7306은 DEPTH_SPREAD_TOO_LARGE, reliable anchor 없음. 이후 현재 검출이 비어도 UNRESOLVED_IDENTITY_REQUIRES_POSITIVE_REIDENTIFICATION 기억이 남는다. 현재 연속성 보완은 이런 미확정 신규 ID를 안전하게 해결하지 못한다. 단순 시간 삭제는 추가하지 않는다.


### 21:43 게시 확인

1차 제출 커밋 e5f888e7481edefd9c8224eec42b80f63d94d51b 일반 push 완료. git ls-remote SHA=로컬 HEAD 확인, 작업본 clean 확인. PR8 Draft 제목/본문을 S2 부분 개선과 버스 a 미해결로 갱신했다. 다음 결과는 같은 노드 소스 해시를 대조한 뒤 별도 결과 커밋으로 반영한다. expanded_02 버스 a 완료: 평가2893틱 이동0. 39416 후속 비교 대기는 유지한다.


### 추가 지연 계측 대기

세션64296은 비교 대기 shell PID74323이 끝난 뒤 같은 내부 S2 bag·읽기 전용 인덱스·ROS domain125로 feature off→on을 같은 span 계측 설정에서 순차 실행한다. scripts/profile_continuation_replay.py는 측정 wrapper이며 정책 함수의 로직을 바꾸지 않는다. timing_off/on.runtime.json 및 timing_off/on_replay, timing_off/on_spans, timing_off/on.log를 사용한다. CPU 경쟁을 줄이기 위해 원본 재생/비교와 겹치지 않도록 대기한다. 이 추가 계측은 미실행 상태이며 도구는 검증 전까지 미커밋이다. 주 정책 소스는 e5f888e 이후 변경하지 않았다.


## 22:01 최우선 재개 지점 — Fusion stream 보호

- e5f888e 이후 Risk의 새 세션 스트림 보호를 미커밋 추가했다. 합의서 먼저 갱신, 재시작 숫자 ID 재사용에도 held 기억 유지/영구 세션 오류, malformed 최초 stream 미바인딩 검사 추가. 기본 false.
- 기존 raw 세션57523(S6 진행 중), 대기39416·64296은 종료했다. 각각 미완료/취소이며 `expanded_02/cancelled_2200.json` 참조. S2 켬·버스 a/b의 e5 결과만 완료다. 기존S6완료 baseline과 혼동하지 않는다.
- 새 세션76815는 checks_stream_01→feature true 기본/규칙 ROS→stream_s2_01 대표 원본 재생 순서다. source 노드 해시가 바뀌었으므로 이 최종버전의 S2 개선 확인 뒤 나머지6종을 새 출력에서 재검증한다. 원본 재복사 없이 verified 내부 사본·인덱스를 재사용하는 --reuse-copy/--reuse-index를 실행기에 추가했다.
- 다음 첫 명령: `tail -n 8 /home/jaey/pp_notes/rules15_policy_resume_20261216/checks_stream_01.log` 및 `tail -n 3 /home/jaey/pp_notes/rules15_policy_resume_20261216/stream_s2_01.log`. 실제 프로세스도 확인하고 중복 실행 금지.
- 대표 통과 이후 s2_rule/lap290_a/lap290_b/s6_rule은 expanded_02/각case/original_copy를 재사용한다. s6_rule/modified/input_index.sqlite는 중단 전 전체 입력 인덱스 생성 후 노드가 실행된 것이므로 manifest+digest 검사 후 read-only 재사용 가능하다. lap_kids는 아직 SSD에서 받아야 한다. rules13 S6/lap_props 비교·동일조건 off/on 비용 계측은 그 뒤 순차 실행한다.
- 제출용 e5f888e 원격/PR8 Draft는 확보돼 있지만 위 새 보호/결과는 검증 뒤 추가 커밋·push·PR 갱신해야 한다.23:30 제출본 확보 목표 유지.


### 22:06 최종 정책 대표 확인·순차 작업 재개

- stream_s2_01은 평가 CSV 누락으로 노드 실행 전 차단. 평가용 소형 CSV만 원본에서 추가 읽고 stream_s2_02로 새 실행했다. 최종 Risk 스트림 보호 소스에서1200틱 재생, 평가767틱 이동716/최초+.400000005s/마지막1초 이동true/응답누락0/원본 바이트 불변. 이전e5 성공을 재사용한 것이 아니다.
- checks_stream_01 Python591+rule25 PASS, 실제 ROS 기능 true 각16 및 legacy 기본/규칙 각18 PASS. s2_stream_receipts.json/validation_stream.json/각stream ROS 영수증으로 이전결과와 분리했다.
- 세션10436: `bash scripts/resume_continuation_20261216.sh`가 remaining_final_01의 S2on→버스a/b→S6→kids, rules13_s6_final_01 비교, lap_props_final_01 비교, timing_off/on 순서로 실행 중이다. top log는 final_serial_02.log. 첫 final_serial_01은 ROS setup의 set-u 충돌로 아무 재생도 시작하지 못했다. setup 직후에만set-u를 켜도록 고쳤다.
- 이 실행은 완료된 내부 복사/기존 read-only CDR 인덱스만 재사용한다. S6 완료 후 재생성 가능한 해당 task의 중단 인덱스만 정리해 내부 공간을 확보하고 hash·재생성 원본 경로를 derived_index_cleanup.json에 남긴다. 원본bag/출력 JSONL/CSV/manifest는 보존한다.
- 다음 첫 명령: `tail -n 4 /home/jaey/pp_notes/rules15_policy_resume_20261216/remaining_final_01.log`와 `ps -eo user,pid,etime,args | rg '[r]esume_continuation|[r]un_continuation|[r]eplay_uncertain'`. 이 전체 script를 기존 출력 위에 다시 실행하지 않는다. 중단된 단계/미완료 case만 새 output으로 지정한다.


### 22:08 원격 제출본 확정

최종 정책 보호 커밋6c09637c4cc77fb512ffc9368905effd1d1d5506 일반 push 완료, 원격 SHA=로컬 HEAD 확인. PR8 Draft 갱신 완료. source 노드 변경은 여기서 고정하고 세션10436의 최종 나머지 재생/비교/비용 계측을 이어간다. profile_continuation_replay.py와 resume_continuation_20261216.sh는 아직 추가 실행 도구 미커밋이며 실제 완료 후 결과와 함께 반영한다. 소형 결과는 기존e5/stream 영수증을 덮어쓰지 않는다.


### 22:17 추가 실제 ROS 재시작 보호

노드 소스6c09637은 고정했다. check_hold_pipeline_ros.py --restart 검사만 추가해 같은 연결에서 실제 Fusion을 파괴/재생성했다. 일반 보류16틱 뒤 숫자ID 재사용 재시작12틱 전부 target0, 이전 held 유지, stream_fault true, 이전 stream binding 유지, Supervisor MRM/latched PASS. restart_ros_01은 결과 기록부에서 mode 문자열에 .value를 호출한 도구 오류라 미완료다. 수정한02 로그/영수증을 보존하고 소형 JSON만 results에 추가했다. 검사 스크립트 수정은 최종 도구/결과 커밋에 포함한다.


### 22:38 최종5종 완료

최종 노드6c09637 바이트 해시를 대조한 partial_final_receipts.json 생성. S2off716/767, S2on504/556(마지막1초false), busa/b각0/2893, S6 0/2941. 모든 완료항목 원본 해시 불변/누락0 확인. 이5개만 완료이며 lap_kids와 비교/전체 비용 계측은 실행 중/대기다. 세션10436 하나를 유지하고 새 전체 재생을 중복 실행하지 않는다. 재생 소스는 계속 고정하고 분석 요약에 capture HEAD/model hash/선언 가정만 추가했다. 대표 S2 off는 커밋 직전 dirty source였지만 현재6c와 모든 노드 파일 해시가 일치한다.


### 22:44 검증 결과 추가 게시

실제 ROS 규칙 wrapper에서도 Fusion 재시작12틱 target0/held 유지/stream_fault/MRM PASS. 완료5종 해시 대조와 기본·규칙 재시작 영수증을 추가 결과 커밋으로 일반 push한다. 온라인 노드 소스는6c09637에서 그대로다. lap_kids·원본 비교·같은 조건 비용 계측은 여전히 세션10436에서 진행/대기다. 이 게시를 필수6종 합격으로 오해하지 않는다.


## 22:47 필수6종 최종 소스 재검증 완료 — 실패 유지

S2off716/767, on504/556(마지막1초false), busa/b각0/2893, S6 0/2941, kids0/3279. source6c 모듈 해시/입력 전후 SHA 일치 확인. 앞5종 누락0이나 kids는8틱 누락이므로 회귀가 남았다. required_final_receipts.json과 실제 사용한 runtime_*.json을 소형 결과로 저장. 전체 문제 해결 실패/declared-profile gate false이며 새 CARLA0회 유지.

remaining_final_01.collection_complete=true. 중단 인덱스만 successful reuse 뒤 제거했고 hash/재생성 원본을 derived_index_cleanup.json에 기록했다. sourcebag/모든판단출력/manifest 보존. **이제 main6종 전체 script를 다시 돌리지 않는다.** 세션10436이 rules13_s6_final_01 modified/PR5 비교→lap_props_final_01 modified/PR6 비교→timing_off/on을 순차 실행 중이다. 다음 첫 명령은 `tail -n 4 /home/jaey/pp_notes/rules15_policy_resume_20261216/rules13_s6_final_01.log`, 실제 프로세스와 해당 batch.json 확인이다. 기다리다 종료된 오래된39416/64296과 혼동하지 않는다.


## 22:53 최우선 재개 — legacy WITHHELD 응답 회귀 수정

- 6c 원본kids에8틱 Risk응답누락(0.24398%) 확인. OVERLAPPING_BOXES일 때 PartialFusion이 새 JSON 없이 유효 WITHHELD를 내는데 continuation_evidence가 json.loads(None)로 기다리다 응답을 잃었다. source실행시간초과가 아니라 실제 새 경로 회귀다. 앞5종은누락0. 기존6종 receipt의 사실 수치를 수정하지 않고 이 한계를 바로잡는다.
- Risk는 header/tick/map/신선도를 검증한 **명시적 legacy hold+JSON없음**일 때만 기존 zero-speed hold 경로로 넘기도록 수정했다. 품질 복원/이동 허용/기억 삭제는 없다. 정상 PUBLISHED에 새 근거 없음은 계속invalid다. 합의서 먼저갱신, unit추가.
- checks_holdfix_01 Python593+rule25 PASS, 실제ROS overlap 기본/규칙 각16틱 응답0속도 PASS. 세션73573의 holdfix_s2_01 대표 재생 중. 이 코드로 영향 검증을 다시 실행한다.
- 기존세션10436 master와 실행중props copy를 중단. rules13_s6_final_01 비교는 이미완료했으나 **수정전6c 결과**이며 최신검증대체불가. props_partial/paired timing은 미완료. 기존파일 보존.
- 다음은 S2 대표 개선 확인 후 internal verified copies로 domain126/127 두 batch를 독립 병렬 실행해 시간을 줄인다. (A:S2on/busa/S6, B:kids/busb) SSD 동시 읽기는없다. 비교/성능은 두 batch 종료 뒤 순차 실행. 새출력 holdfix_*을 사용하고 이전script/결과 위에 재실행하지 않는다. 신규guard 수정 뒤 source는 다시고정한다.


## 22:58 최신 제출 소스 — legacy hold 응답 보완

S2 holdfix_s2_01은1200틱 새실행/평가767중716이동/마지막1초true/누락0/원본불변. Python593+rule25, overlap기본/규칙각16틱 zero reply, 실제Fusion재시작 기본/규칙각12틱 target0·held유지·MRM을 최신 소스로 통과했다. 이 수정과 영수증을 커밋·일반push한다. 앞선6c/b8 결과(특히kids8누락)는 이 최신 source의 결과로 바꾸지 않는다.

세션20312가 scripts/run_continuation_holdfix_20261216.sh 실행중. 병렬PID82978(domain126:A S2on/busa/S6),82979(domain127:B kids/busb). 내부사본에서만 읽고 child별 새output holdfix_A_01/holdfix_B_01을 사용. source내용을 여기서 고정했다. 다음명령은 각 holdfix_A/B_01.log와batch.json 및 실제프로세스 확인. 두묶음 종료뒤 holdfix_rules13_01(modified/PR5,기존검증사본재사용)→holdfix_props_01(modified/PR6,새원본복사)→holdfix_timing_off/on 순차. 부하가 겹치는 A/B 지연을 정책비용 paired 결과로 쓰지 않는다. 기존중단master10436은종료, 새master중복금지.


## 23:48 마지막 완료 지점 — 모든 최신 재생/비교/비용 수집 종료

HEAD13166a5에서 source 고정. session20312 exit0 수집종료, 잔여 ROS/재생 프로세스 없음. holdfix_s2/A/B/rules13/props batch모두collection_complete=true, off/on1200틱씩끝. **시나리오 합격은 아님**. 최신8종 모든 모듈 hash와 원본대응 사본 전후SHA대조/필수6종 누락0. kids누락8개 동일tick에서Risk1/target0/READY복구, 이동0은미해결. S2off716/767,on504/556(last1sfalse),bus각0/2893,S6 0/2941,kids0/3279.

rules13S6 932틱 PR5와Risk/target/emergency/Fusion차이0,초기s0 mode메시지1틱차이. props1904틱 PR6와모든비교차이0. 두사례평가suffix는종점1표본이라1초gate/실주행완주로세지않는다. pairedoff mean52.460/p9564.567,on77.418/96.732ms;ground검사평균19.849ms,50ms미달. 새CARLA0. 현재GPU는열거되지만실행파일/서버/Docker/torch/ultralytics미확보. 이전GPU실패기록과현재상태구분.

현재SSD마운트rw(재개23:36), task는mount/원본쓰기를하지않음. 초기ro를전체시간대ro라고기록하지않는다. 최근USB/reset/I/O새오류없음. 원본대응내부사본을그대로보존. 구중단resume실행기는Linux retired_resume_continuation_20261216.sh로보존했고최신완료실행기는scripts/run_continuation_holdfix_20261216.sh다.

새정리도구실행: scripts/finalize_continuation_results.py --root /home/jaey/pp_notes/rules15_policy_resume_20261216 --output .../closeout_01 (exit0;8종 source hash·8복구tick·두비교·동일조건을assert). 결과232KiB를Git소형결과로복사. 다음첫명령과잔여근본C정책/성능/실주행작업은 docs/rules15_continuation_closeout_20261216.md 참조. 기존전체재생반복금지. 제출code/검사는22:58push확보,전체결과정리는중단뒤23:36재개해마지막커밋/push/PR8 Draft에확정한다. 23:30전체게시완료로소급하지않는다.
