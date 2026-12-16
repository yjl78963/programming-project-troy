# 2026-12-16 rules15 후속 체크포인트

브랜치: `feat/yongjae-object-evidence-20261216`. 기준 HEAD: PR6 `fa05b8948f49b72b5aaaca9a574c40f450e6ede0`. 최종 게시 HEAD와 PR은 GitHub 브랜치/PR 및 완료 보고에서 확인한다. main 직접 push·force push·자동 병합·팀원 메시지는 하지 않는다.

## 완료

- KST 17:35 시작, 17:38 PR4/5/6·main PR7/팀원 브랜치 확인. 기존 작업본 없는 별도 정확한 SHA 작업 사본 준비.
- 5 audit 케이스의 27프레임/26박스·대표 RGB/SVG·CSV, rules13/15 7개 capture/덤프/launch, rules15 stuck_diag를 대조. 5 audit의 capture 바이트/모델/bag manifest 일치 확인.
- 객체별 현재 측정/불확실 박스 전달, A/B/C/D stopping-horizon 분류, 근거 계약 gate, 불확실 객체 기억·Fusion 실행 식별자, 정상 객체의 Risk 반영 구현.
- 원본 whitelist 재생기와 출처/실패 gate·프로필 준비 도구, 진단·규칙 검출 입력 수집 보완 작성.
- native gcc 빌드/`native_verified`, 적용 가능한 단위 검사와 rule core, 합성 정책 비용 측정. 최종 수치는 `results/rules15_20261216/validation.json`과 `policy_microbenchmark.json`에 보존.
- 최종 로컬 검사: 적용 가능한 526개 + 규칙 core 25개 PASS, 환경 의존 22개 항목/모듈 미실행. 126개 소스 SHA 일치. 합성 CPU p95 이전0.047/신규0.835ms이며 전체 경로 50ms 달성 결과가 아니다.

## 현재 차단과 미검증

SSD 실제 마운트/접속 경로 미수신. 이 클라우드에는 ROS2·Docker·NVIDIA/CARLA가 없다. 원본 재생 0/새 CARLA 0/실제 노드 연결 0. S6는 같은 시나리오·C3이지만 서로 다른 bag이므로 회귀 미확정. 원래 실패 4종 해결, 전체 50ms, 실제 출발·충돌·완주도 미검증이다.

현재 데이터에는 검증된 metric-bound 계약이 없고 B 이동 허용은 기본 비활성이다. C의 신원/경로 근거가 부족하면 자동 해제하지 않는다. 코드만으로 원래 장기 정지 해결을 주장하지 않는다. 21시 제공 가능한 것은 Draft 코드/분석/실행 안내이며 연구실 통과본은 아니다. 남은 현장 일정은 담당 김재원·이용재와 협의 필요다.

rules13/15 녹화 명령에 `/perception/rule_detections`가 없어 전체 규칙 재계산에 추가 입력 준비가 필요하다. 원본 metadata에서 확인한다. 기존 rule/Risk 결과를 재발행해 새 판단으로 세지 않는다. 수신 Fusion/Health 전체 runtime dump도 불완전하여 준비 프로필은 선언 조건 재생으로 구분했다.

## 다음 첫 명령

연구실 새 브랜치 폴더에서 ROS 환경을 읽고 실제 경로 변수 설정을 마친 뒤:

```bash
python3 -B scripts/prepare_uncertainty_replay.py --capture-dir "$TROY_CAPTURE_ROOT/s2_norule" --ground-z 0 --output "$TROY_REPLAY_ROOT/s2_norule.runtime.json"
```

이후 [연구실 안내](../lab_rules15_object_policy_20261216.md)의 원본 S2 재입력을 수행한다. 성공 기준은 audit exit0이 아니라 원본 조건 근거와 안전한 이동 허용 요청이다. 그 gate 실패 시 먼저 근거/정책을 보완하고 새 CARLA 통과본으로 보내지 않는다. SSD가 없으면 원본 재생 성공을 기록하지 않는다. 55GB의 새 Drive 전송을 요구하지 않는다.

로컬 재검사는 `python3 -B scripts/check_uncertainty_local.py --output <새 경로>`다. 기존 결과와 최초 환경 의존 오류를 덮어쓰지 않는다. Git CLI 인증 부재 때는 승인된 GitHub 연결 API의 fast-forward 게시를 사용하며 원격 SHA와 로컬 HEAD를 대조한다. 실패하면 로컬 커밋을 보존하고 `git push -u origin feat/yongjae-object-evidence-20261216` 재시도 명령과 실패 원인을 남긴다.

## 게시·공유 상태

구현 커밋 `5e62f3a45fed83cec0eea2ebe69c41bc7850d3c7`을 작업 브랜치에 게시하고 Draft PR #8을 생성했다. 당시 원격 SHA=로컬 HEAD/clean 확인. 이 절과 전송 상태의 후속 문서 커밋은 구현 소스를 바꾸지 않는다.

Drive 압축파일 업로드는 자동 승인 심사가 비공개 코드/분석 자료와 미검증 공유 범위를 이유로 거부했다. 추가 권한 조회에서 대상과 부모 폴더의 `anyone:writer`를 확인했다. 공유 권한을 임의로 바꾸거나 우회 업로드하지 않았다. 공개 범위를 알린 사용자 승인을 요청했고 현재 보류 상태다. 코드/검증 요약은 비공개 GitHub에 보존했다. 승인 없이 이 업로드를 재개하지 않는다.
