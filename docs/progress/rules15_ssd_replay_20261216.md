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
