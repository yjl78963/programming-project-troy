# 2026-11-10 작업 카드

**발표 전 최신 준비:** [공유 폴더](../../shared/presentation_2026-11-12/README.md)와 [담당별 남은 작업](../../shared/presentation_2026-11-12/REMAINING_WORK.md)을 따른다. ZIP·실행 방법·실험/버전 표·발표 초안을 저장했다.

00:49 KST에 GitHub 브랜치 4개, PR/이슈 목록, PR #3 댓글·리뷰·인라인 코멘트를 재조회했다. 직전 반영 이후 새 팀 변경은 없다. main b3a2a26c, control 6229322, bridge 98122333, 검증한 trial 4bd1995를 유지한다. PR #3은 open이며 병합되지 않았다. [조회 및 배포 해시 확인 기록](../results/repository_update_2026-11-10.json).

## 1. 완료: 현재 노트북의 Supervisor 검사

일시 risk/AEB 응답 누락의 영구 latch 완화(A)가 최우선이다. 검증된 4bd1995의 배포 파일 8개 해시가 모두 동일하다. 기존 순수 로직 16개·ROS 20개와 회귀 48개의 통과 기록을 재사용하며, 이번 문서 갱신 때문에 같은 검사를 다시 돌리지는 않았다. 사용자 노트북의 새 정책 ROS **20/20 PASS**를 수신했다. HTML/JSON이 정확히 일치하고 소스 20개 해시를 검증했다. [사용자 보고서 확인](../results/supervisor_response_grace_user_report_2026-11-10.json). 순수 로직의 별도 전체 로그는 미첨부이며 기존 클라우드 16개 검증과 구분한다.

아래는 완료한 CPU ROS 검사 명령의 기록이다. 같은 검사를 다시 실행할 필요는 없다. 새 장비나 CARLA 서버 설치는 선행 조건이 아니다. 설치기는 원본 부모 코드와 검토된 주석 차이를 검사하고 기존 trial 파일을 백업한다. 기준 소스가 다르면 중단하며 D44 private Fusion을 덮어쓰지 않는다.

```bash
bash <<'RESPONSE_GRACE_START'
set -e
cd ~/programming-project-troy
trial_rev=4bd1995bab3876cacdfa900346823d64dbd128b1
git fetch origin "$trial_rev"
trial_installer=$(mktemp /tmp/pp_response_grace.XXXXXX.sh)
git show "${trial_rev}:scripts/install_integration_p0_trials.sh" > "$trial_installer"
bash "$trial_installer" "$trial_rev"
bash scripts/run_supervisor_response_grace_checks.sh
RESPONSE_GRACE_START
```

통과 표시는 `SUPERVISOR_RESPONSE_GRACE_CHECK_PASS`다. `~/pp_notes/supervisor_response_grace/`에 생성된 index.html·summary.json·마지막 터미널 출력을 확인한다. 기본 전체 실행은 기존 정책이며, 새 정책은 아래 명시적 선택으로 시험한다.

## 2. 지금 진행: 팀원의 기존 통합 작업본에서 실제 S2/S3 회귀

사용자가 **팀원이 기존 통합 환경에서 실행**한다고 확인했다. [팀원 전달 자료](../handoffs/response_grace_2026-11-10/README.md)에 설치·검사·상태 기록 스크립트와 비교표를 저장했다. 먼저 S3 proposed 한 건을 확인하고 S2/기준 A로 진행한다. 이미 CARLA 폐루프가 동작한 통합 작업본에 같은 커밋의 `install_presentation_trials.sh`를 적용한다. 사용자 노트북의 개별 검사 폴더를 전체 통합 환경으로 간주하지 않는다. 별도 PC를 새로 마련한다는 뜻이 아니다. [통합 설치·선택·진단 카드](../supervisor_response_grace_notes.md)를 따른다.

- 전체 launch에서 `p0_trial:=true response_grace:=true`를 명시하고 이전 scenario/controller/conf/lockstep 등 인자를 유지한다.
- S2 4.5m·14m, S3에서 제안 방식과 기준 A를 같은 conf 0.7/0.1배속 조건으로 비교한다.
- 첫 응답 누락 틱은 목표 0/emergency=true, 다음 신선한 응답은 그 판단으로 복귀, 11번째 연속 누락 또는 시간 한계 초과는 지속 latch여야 한다.
- INPUT_MISSING_GRACE/RESPONSE_RECOVERED와 PEDESTRIAN_YIELD/AEB_TTC를 함께 수집한다. 원시 CSV·로그·영상으로 실제 정지 원인과 복귀를 구분한다. 새 상태 토픽은 기존 CSV에 자동 포함되지 않으므로 별도로 수집한다.

가능하면 11/11 오전 회귀 결과를 확보하고, 11/12 통합·발표 전 실제 확인 범위를 정리한다. 기존 S2 제안 방식의 INPUT_MISSING 정지를 보행자 판단 성공으로 발표하지 않는다. AEB 출발 성공은 팀원 보고이며 14m 충돌 문제가 해결된 것으로 간주하지 않는다.

## 3. 뒤로 유지할 작업

관측 중인 아이의 양보 해제(B)와 AEB 곡선 모델(C)은 최신 팀 요청대로 11/13 이후에 검토한다. 노트북 CARLA 서버 준비기는 저장해 두고 A의 선행 조건으로 추가하지 않는다. conf 0.6 복귀·일반 객체 부분 실패·velocity_unknown 계약·처리량 개선도 이번 단계에서 완료로 기록하지 않는다. 팀원 답변은 [미발송 초안](../drafts/2026-11-09-presentation-reply.md)에 보관한다.
