## 2026-12-16 rules13 원본 센서 분석 도구 구현·검증 재개

작업본/브랜치 동일, 시작HEAD ed14cd6 clean. 직전 재개 시 공유rules13목록에는 원본bag추가없음·PR6새리뷰없음 확인. 이때 제안만 한 원본 투영/깊이 도구를 이번에 실제 구현함.

- scripts/audit_fusion_support_bag.py: 원본/설정/소스해시·동일tick/stamp·TF 확인, bbox별 독점/공유점·깊이군집·발광선·자세와RGB SVG/CSV/JSON 오프라인 추출. 제어발행/GT입력없음. runtime ground/feet 미완전덤프이므로 조건부 재구성만 제공, 경로밖인증/전체Risk재생 아님.
- scripts/test_final_sensor_support.py 신규24 + 기존script74 = 98 PASS. SQLite/MCAP CDR합성입력, 실제CLI합성MCAP→이미지/CSV/JSON 생성·원본해시불변. 기존620검사소스해시모두동일해 빌드/ROS결과재사용.
- results/rules13_20261216/support_audit: 소형검증·합성예시·5실행대표tick계획(미실행). 전체원본/로그 pp_notes/rules13_20261216/support_audit_resume_01. 실제rules13원본분석0/새CARLA0·50ms미측정·장기정지미해결·main보류.

pp_share에 `rules13_support_audit_20261216.tar.gz` 업로드·원격SHA256/MD5/크기일치확인. 소형게시영수증 `results/rules13_20261216/support_audit/publication.json`.

상세 [원본 도구/연구실 명령](../rules13_raw_support_audit_20261216.md). 다음: 연구실 외장원본에 해당명령 실행→RGB/점군집/발깊이/자세대조→정당화 가능한 제외기준 검토. 기존범위대로 작업브랜치 일반push·PR6갱신하며 팀원직접메시지/병합 없음.

---

## 2026-12-16 rules13 후속 분석·최소 수정·게시 작업

새 worktree `/home/jaey/programming-project-troy-rules13-20261216`, `feat/yongjae-rules13-evidence-20261216`, 시험결합7da9a8a 기반. 기존 dirty PR5검토본 보존. 최신팀원9537953, PR5원격c798a9e 확인. AGENTS없음/README 및 사용자 협업지침 적용.

7실행 capture의 소스287개씩 Git SHA 일치·scenario/bridge/CSV/event 무결성 확인. 버스 지속박스/입력분포차이, S2·아이의 실제GT 일치 확인. 정상측정이 DEPTH_SPREAD/TRUNCATED와 함께 유실되는 경로만 수정하고 불확실 박스는 WITHHELD/속도0 유지. 장기정지·새50ms·새CARLA/센서재생 미해결/미실행. 검증19검사Python620/기존ROS36 + 보류기본18/규칙18 + 실제부분Fusion pipeline2×16틱 통과. 최신팀원 별도결합충돌0·8패키지·규칙 pipeline2×16틱/코어통과. main통합보류, 상대리뷰로 결정.

상세 [후속 보고/재개명령](../rules13_followup_20261216.md), 소형 results/rules13_20261216, 원본 pp_notes/rules13_20261216/received. 후속 PR은 시험결합 브랜치를base로 이번diff만 분리, PR5head 변경없음. 구현8a0d700 일반push 후 [Draft PR6](https://github.com/yjl78963/programming-project-troy/pull/6) 생성·원격head 확인, PR5본문 최신화/head보존. pp_share 전체검증 압축 업로드 후 크기/SHA256/MD5 일치 확인(초기rclone scope403은 connector로복구). 게시영수증 results/rules13_20261216/publication.json. 다음은 정확한 원본구간 확보·투영/깊이/자세 분석. 팀원초안은발송안함.

---

## 2026-12-16 PR5 rules10/11 후속 수정·재검토 완료 (로컬)

작업본 `/home/jaey/programming-project-troy-fix-20261215`, `feat/yongjae-response-yield-20261215`, 기준e8fdcbd. 7실행소형원본과GitHub PR4/5·팀원최신ce168e4확인. Gmail해당기간알림없음. 기존dirty결합본보존, 새결합검증본 `/home/jaey/programming-project-troy-pr5-review-20261216`.

- 연속25정상틱→50틱창/정상40틱/끝3정상틱/정지0.1m/s이하/최소2.45초. 보류는창을전부지우지않되현재요청은0속도. 실제손실·Health·estop·충돌·held ID보호유지. rules10저장입력gate재계산은양lap최초정지보류후2.75초에해제가능, 실제재주행성공아님.
- 위치미확정·잘린박스/방위만으로보도보행자제외는근거부족으로채택하지않음. 요청의한계문서화선택. S2·rules9/11일반스쿨존지원완료아님. 지속보류는정지유지하며문제해결로보고하지않음.
- rules10 node span비활성확인. PJp95 lap84.485/86.983ms; 발행구간31.684/33.235, 발행뒤명령56.348/57.533. p95합산금지. rules11아이Risk응답있는행p95=60.001,없는행830.177ms로응답대기경로확인. 개별노드증가원인미계측. Fusion/Risk입력도착즉시drain, 유휴span미기록, tick/stamp분석연결수정. 새50ms달성미검증.
- 빌드기본8/결합8패키지PASS, 최종19검사Python609·기존합성ROS36PASS. 보류ROS기본18/규칙18PASS. 타이머없는기본센서pipeline16틱/실제부분Fusion+rule16틱PASS. 팀원규칙코어PASS. 두번째리뷰후계측시작점검증보완, 최종소스해시/결합수정11파일일치.
- main통합보류. 미래순서선행85cb880→PR4→수정PR5→팀원ce168e4. main은아직선행구현미포함, PR3닫힘/미병합. 상대리뷰·원래bus290 lap2회·S2규칙끔/켬·S6·보도아이/출발점아이·지연재측정gate필요. 새CARLA0회/센서bag재융합0회.

상세 [후속 수정/판정](../pr5_revision_20261216.md), `results/pr5_revision_20261216/verification.json`. 원본/초기검사는 `/home/jaey/pp_notes/pr5_revision_20261215`. 이번변경은로컬커밋, push/PR게시/병합없음. 최종커밋은 `git log -1 --oneline`으로확인한다. 재개첫명령 `git status --short --branch` 후위문서의최종결합·연구실gate를진행한다.

---

## 2026-12-15 팀원 요청 구현·검증·작업브랜치 게시 완료

작업본 `/home/jaey/programming-project-troy-fix-20261215`, 브랜치 `feat/yongjae-response-yield-20261215`. PR4 기준c06f752·팀원 최신26364db 확인. AGENTS.md는 없으며 사용자가 직접 준12/14 협업 지침을 적용했다. 기존 smoke 작업본clean 보존, main/팀원브랜치 변경 없음.

1. 완료: 공유 rules6/7/8의6실행 소형 원본 CSV·이벤트·bridge 해시 확인, same tick/stamp2291→2303 래치와lap_b 반복12틱 보류 추적. Fusion 명시적 보류→Risk 속도0 요청, 정지 후25정상틱 복귀 구현. 실제 손실/Health/estop/충돌/MRM latch 유지. 다음은 연구실 raw2289~2303 재생. 원본 `/pp_archive/2026-12_bags/rules7_20261215/lap_rule/bag`은 이 호스트에 없고 새 센서 재생0회.
2. 완료(로컬): rules7 S2는ID1 유지·해제 근거 반복 초기화로, 과거ID1+2고착과 다름을 확인. 도로 밖 추가여유·작은속도잡음·기존horizon 조건만 보완. ID이전·다중보행자·고장 latch 회귀 유지. 실제0.1/1배속 S2/S7 재출발은 미검증.
3. 완료(분석/구성): 기본가장자리LiDAR+person C3는 중앙차량 미지원, 최종결합 rule_risk/LaneObstacle 책임과rule_stops=true/lane_obstacle=true 필수 명시. 팀원 차로변경 중복구현 없음.
4. 완료(도구): bridge 센서대기/발행/명령/제어 구간과 단계별>50ms율 추가. callback에서terminal Fusion 도착시drain 호출. detector병목 가정 없음. 실제50ms 달성·개선량 미측정.
5. 검증: 8패키지 빌드, Python595/기존합성ROS36 PASS. 최종19검사release_checks source hash 일치. 새보류ROS 기본/규칙각14 PASS, 실제Fusion→Risk→Supervisor 합성센서16틱 PASS. 별도결합폴더에서PR4+팀원 최신+이번수정 빌드/규칙코어PASS. 계측삽입 위치1곳은기존차로변경 호출과 모두 보존해해결했다. 초기사전검사/시험설정실패는pp_notes/team_20261215/earlier_checks와원본로그에 보존.
6. 시험행렬: smoke16/비교48 새경로prepared-only. comparison48의시나리오SHA가received_02와48/48동일. 핵심회귀→S1buffer5/S7→전체비교gate, 원래조건변경없음. 최신Git한바퀴는버스362이므로원래290은rules7 저장scenario 바이트그대로재시험해야한다.

상세 근거 `docs/team_response_yield_20261215.md`, 설치/재시험 `docs/lab_team_fix_20261215.md`, 소형결과 `results/team_fix_20261215/summary.json`. 큰자료는 `/home/jaey/pp_notes/team_20261215`, 공유원본 `pp_share/pp_runs/integ/rules{6,7,8}_...`. 새자료 공유목적지는pp_share/pp_runs/integ/teamfix_20261215/<새batch>. 연구실수집 김재원·분석 이용재,12/16통합전우선시험시각은협의필요. 수집exit0/review완료는시나리오합격아님.

게시 완료: 구현·검증 커밋 `edf32ae1a1168cfe7b6da46d154775c6c85e7d1d`를 작업브랜치에 일반push하고 원격SHA 일치 확인. [후속 Draft PR #5](https://github.com/yjl78963/programming-project-troy/pull/5) 생성, base는 PR4 head. 이 게시영수증만 더한 최종 HEAD는 `git rev-parse HEAD`와 원격으로 확인한다. 자동병합/force/main push 없음. 다음첫명령 `git status --short --branch`와`git rev-parse HEAD`; 게시완료뒤다음은연구실안내의새clone/결합/원본재생이다. 기존실행/유효검증은재사용한다.

---

## 2026-12-14 GitHub 공유 요청 체크포인트

**게시 확인 완료:** 일반 push로 작업 브랜치를 생성했고 [Draft PR #4](https://github.com/yjl78963/programming-project-troy/pull/4)를 새로 만들었다. Base는 feat/yongjae-final-validation-20261130/85cb880이며 PR3은 재사용하지 않았다. 첫 게시 SHA는 `458ff79f52a9047acd89f7a6aa49b3e88ee7717f`; 이 링크 기록을 포함한 최신 SHA는 `git rev-parse HEAD`와 PR head_sha로 확인한다. [GitHub 실행 안내](https://github.com/yjl78963/programming-project-troy/blob/feat/yongjae-lab-smoke-20261214/docs/lab_smoke_received_20261214.md)에 새 clone/checkout·C3·빌드·검사·수집 명령이 있다. Draft 유지, 병합·main 변경·force push 없음.

사용자가 `/home/jaey/programming-project-troy-smoke-20261214`의 `feat/yongjae-lab-smoke-20261214` push와 Draft PR 생성을 명시적으로 요청했다. 기준 `0f09bfa4d096f66282de0c5b7608ad7a6823eb13` 이후 사용자 변경은 없었고 clean이었다. root/상위/저장소 AGENTS.md 없음, README 협업 규칙 확인. 원격은 yjl78963/programming-project-troy이며 base 후보 final-validation의 원격 HEAD와 merge-base가 모두 `85cb88022874638b4efa2b8b533a290da45738b3`다. 같은 head의 기존 PR 검색 결과 없음. PR3은 재사용하지 않는다. 새 팀 브랜치 feat/jaewon-final-scenarios는 변경하지 않는다.

`docs/lab_smoke_received_20261214.md`에 GitHub 새 폴더 clone/checkout, 기존 C3 SHA256 확인, CUDA/검출기 import, 빌드/native_verified, 로컬 검사와 연구실 재수집/review 순서를 보완했다. 모델·bag·인증정보는 추가하지 않는다. 온라인 소스 변경 없이 기존 Python592·합성ROS36 검증의 파일별 소스 해시를 확인하고 재사용한다. 새 CARLA0회와 comparison48 prepared-only·현장 성공 판정 대기를 그대로 명시한다.

이 단계의 허용 범위는 일반 push와 Draft PR 작성/갱신까지이며 병합·main 변경·force push는 하지 않는다. 중단 후에는 PR4의 head SHA와 로컬 HEAD를 대조하고, 이미 게시된 커밋을 다시 생성하거나 PR을 중복 생성하지 않는다.

---

## 2026-12-14 재인증 후 실제 자료 분석 완료 체크포인트

`/home/jaey/programming-project-troy-smoke-20261214`, `feat/yongjae-lab-smoke-20261214`. 최신 지침은 `docs/lab_smoke_received_20261214.md`. 아래 이전 자료 미접근 기록은 역사 상태다. 원본은 pp_notes/lab_smoke_20261214에 보존했다.

- 세 light archive·6capture 해시 검증, 원본 smoke exported records 재review16/16 recorded_requires_review. 시나리오 합격 아님.
- raw S6 van/bus7.3GiB 확보, 전체 SHA256 capture manifest와 일치. 각240틱 센서/ego/route/TF 재생. van 기존 ROI가 후면 폭을 잘라 shape gate 탈락하는 원인 확인. 우측 인접 차로 띠만 추가, 나머지 gate 유지. van후보75000/cap감속75044/trigger75077, bus82184/82231/82272. 새 충돌0·정지여유2m는 CARLA 대기.
- s2fix1272 held1,2→새ID해제뒤1고착을 확인. 미확정 새ID→확정 전환을 처리하도록 보완하고 최근 identity anchor를 positive release 관측과 분리했다. 모호하면 정지 유지. S7 둘째 종점 여유0.381m·첫 보행자와1mm 간격; 복사본만10.75/10m 이동으로 분리하는 옵션 추가. 원본 YAML 유지.
- S1 원본 front 기준 초과4틱1651~1654 확인, buffer5m 한 경로 수정 유지. S3R1은실제3틱11883~11885 Risk STOPPING_ENVELOPE_EXCEEDED 요청이며 입력 누락 원인이 아님. 새 후보정체와 지속정지/완주 제약은 남음.
- 요약6개800ms초과26틱 전부 WAIT_OBJECTS. node compute 병목으로 단정하지 않는다. half비교 두 쌍의 시나리오/소스/모델/나머지 설정 동일 확인. 1배속설정과 실제0.46~0.49배 구분.
- received_final_checks: Python592건·합성ROS36사례PASS. 기존 검증 source hash는 변경 시점별로 보존. 새 CARLA0회, comparison48실행보류. `6dea5bd` 미확정ID·복사본간격, `84b9d38` G수정. 마지막 증거/준비 커밋은 git log로 확인한다.

재개 첫 명령 `cd /home/jaey/programming-project-troy-smoke-20261214 && git status --short --branch`. 다음은 위 최신 문서의 연구실 s2_8→s7→s6_van/bus 명령이다. 중간 prepared-only batch는 보존하고 received_02만 사용한다. 로컬 커밋, push/병합/팀메시지 없음.

준비 완료 기준 코드 `0831a11db02ea523c3e1e659ceb995de388b4d7d`, received_final_checks의 소스 해시와 일치. received_02에16/16/16/48개 batch 생성·S7 dry plan0(실행폴더 미생성), `batch_preparation_received.json`에 기록했다. 로컬 전달 bundle은 pp_notes/lab_smoke_20261214/troy-smoke-fix-20261214.bundle. 마지막 체크포인트 커밋은 문서/준비 영수증만 바꾸며 온라인 소스는 동일하다. 연구실 설치·수집 명령은 최신 문서 그대로 따른다.

---

## 2026-12-14 연구실 smoke 후속 체크포인트

새 작업본 `/home/jaey/programming-project-troy-smoke-20261214`, 기준 `85cb88022874638b4efa2b8b533a290da45738b3`. 기존 final/closeout와 실험 원본은 보존했다. 상세 원인·한계·연구실 재수집/review/48회 명령은 `docs/lab_smoke_followup_20261214.md`에 있다.

브랜치 `feat/yongjae-lab-smoke-20261214`. `5a05c98` 평가/S1, `13a0ba6` held ID수정. 노드 계측/후속 도구와 증거는 마지막 체크포인트 커밋에 포함한다. 계측 활성 ROS4사례 통과(risk/supervisor9종 stage 기록, detector/Fusion/실제 LiDAR worker 성능은 미측정). `/home/jaey/pp_notes/lab_smoke_20261214/`에 16/16/16/48개 prepared-only batch 생성, CARLA실행0회.

- review 영면적 GT 호출 경로와 ID별 held 고착을 코드/합성 입력으로 확인·수정. visible_pixels 누락·역전 bbox는 계속 오류. 정지 후보 기준과 판단 안전 조건은 완화하지 않았다.
- held ID 이전은 최근 관측·1m·속도/위치 연속·후보 유일성을 요구한다. 옛 held를 제거하고 새 실측에서 해제 1초를 다시 센다. ID 불변·다른 보행자·복수 후보·sensor latch 회귀 통과.
- S1 설정 buffer_distance=5m 한 경로만 적용. 실제 front-face 경로 투영/실속도 평가 추가. 원본 시나리오 YAML은 유지하고 새 batch 복사본에만 --cross-distance10을 제공한다. 실제 도로 바깥0.5m 이동은 현장 형상 검증 대기다.
- S6 후보 제외 진단, S3/입력 grace 전후 분석기, 선택적인 노드별 wall/thread CPU span과 통계·bridge 연결을 준비했다. S6 후보 확대, S3 안전장치 해제, 프레임 생략은 하지 않았다.
- 8패키지 빌드 성공. `results/smoke_fix_20261214/checks_final/validation.json`: 필수 검사 전체 PASS, Python 검사587건·합성 ROS35사례. 새 ID변경 ROS 사례 포함. 최초 진단 JSON 직렬화 실패 로그 checks_01과 수정 후 checks_02도 보존했다.
- smoke 원본과 12/13 light 묶음 3개 모두 접근하지 못했다. rclone invalid_grant, 연결 Drive 검색/하위 목록에서도 자료 미발견. 사용자 보고 수치는 직접 검증으로 바꾸지 않았다. CARLA 실행0회·원본 재review0건. s6_van 충돌·s3_r1 emergency/99.3m 정지·S1 212m 정지 원인·840ms 발생 단계는 미확정이며 comparison 실행을 막는 제약이다.

재개 첫 명령:

```bash
cd /home/jaey/programming-project-troy-smoke-20261214
git status --short --branch
git log -4 --oneline
cat docs/lab_smoke_followup_20261214.md
```

자료 접근 복구 → SHA256/안전한 tar 목록 확인 → 원본 밖 추출 → smoke16건 별도 review → s2fix/rt1/rt1half 타임라인 분석 → s6_van/bus 원본 후보·충돌 이동 관계 → s2_8/s7 새 batch 현장 회귀 → S1/S3 및 영향 조건 → 별도1배속/half 비교 → 선행 통과 뒤 comparison48회 순서다. 기존 검사 결과는 영향이 없으면 재사용한다. 원격 push·PR·팀 메시지 없음. 로컬 커밋 SHA는 `git log -1 --format=%H`로 확인한다.

---

## 2026-12-09 사용자 요청에 따른 GitHub·Drive 게시

사용자가 오늘 작업의 GitHub 커밋·push와 Drive 공유 폴더 업로드를 요청했다. 최종 검증 브랜치 feat/yongjae-final-validation-20261130에 구현·결과·문서를 커밋한다. 기존 PR3은 closed이며 그 브랜치를 덮어쓰지 않는다.

Drive pp_share 업로드 완료: https://drive.google.com/file/d/1IKK0dBv8Ne_3rJ9ZgwEdrebgUfMJBHu9/view?usp=drivesdk
크기6,198,813B·SHA256 7eb3f9bdece24516f425847bc706412f1e8b63226f8597591fbc0c88880ce60a 및 shared=true/부모 폴더를 readback으로 확인했다. 기능·평가574건/합성ROS34경우/새8패키지 빌드 통과. 패키지 소스1,184개가 Git 작업본과 일치함을 확인했다. 오늘 기능 소스 변경 없이 게시 안내와 이 기록만 추가했다. 상세 전달/재개 기준은 docs/published_handoff_20261209.md다. GitHub push 영수증은 저장소 밖 pp_notes/final_closeout_v2_20261209/publication_receipt.json에 보관한다.

---

## 2026-12-09 최종 V2 로컬 범위 종료

현재 작업본: programming-project-troy-final-20261130 / feat/yongjae-final-validation-20261130, baseline HEAD 726d065903ed53784b4b62f7d2924f071dd297cd. 아래 이전 중단 기록·CARLA 다운로드 재개 지시는 역사 기록이며 현재 지시가 아니다. 이용재 PC의 CARLA 실행은 하지 않는다.

D5/E2/B/C/G, 크리프51조건·속도격자90조건, S7 final_restart_0p2, 불가피 제외0개, 인지+판단 계측과 평가를 반영했다. 원본830틱 재생은 계산 최대48.76319ms·발행28.26734ms로 PASS했다. 최신 검증은 results/final_closeout_v2_20261209와 docs/final_scope_closure_20261209.md를 따른다. 한 개 최종 전달 압축을 별도 설치/빌드/회귀 확인 후 제공한다. raw bag·모델·빌드·인증정보는 압축 소스에 넣지 않는다. 김재원 실제 주행 뒤 이용재 결과 분석·수정·발표 확정은 남아 있다. GitHub push/PR/메일 발송은 하지 않았다.

---

# 남은 로컬 작업 통합 마무리 — 2026-12-09

사용자 “남은 로컬 작업 진행”, “작업 계속 진행”에 따라6~8순위의 이용재 쪽 준비를 완료했다. 기존 중간 전달본은 추가 적용하지 않고 최종 troy-final-20261209.tar.gz 하나로 전달한다. 팀 메시지 발송·GitHub push 없음. 실제 CARLA 확인은 김재원 담당이며 성공 판정은 아직 미확인이다.

- 6순위: S6 차로·R1/R2 도로폭 기본값,16개 필수 조건, F1 주입/Health/MRM/제동/감속/정지 단계, 가시성 근거 기반 재현율·관측→제동, 기존 S1/S3/S2/S7 상세 분석을 통합했다. 원본 시나리오와 공식 S7 조건은 보존했다.
- 7순위: 제안/AEB/고정서행48회 비교·90회 격자·시드/반복 실행표, 소스/모델/물리/날씨/파라미터가 같은 실행만 비교, 배속/자료 변조·누락 거부를 준비했다. 구간 속도 상한을 실제 진입 속도로 간주하지 않는다. 회피 불가 조건 분류에는 실제 제동/형상 근거가 필요하다.
- LiDAR: 동일 binary64 연산 순서의 해시 검증 C 확장을 빌드했다. GIL 없이 투영을 수행하고 미빌드/다른 소스는 NumPy로 복귀한다. 최종 수집기는 native_verified와 고정 C3를 요구한다. 원본830틱 전체 출력이 이전 NumPy와 일치했다.
- 원본830틱 ROS 50ms 입력 실험: 실제 평균50.107ms, 계산 최대44.774ms/p9526.918ms,50ms 초과0. 발행 최대31.111ms. 전체 파이프라인이나 CARLA 폐루프20Hz를 입증한 결과가 아니다. 이전 초과 기록은 보존했다.
- 8순위: 코어/직렬화/평가551개+합성 ROS13건 PASS. scripts/run_final_local_checks.py, run_final_matrix.py, 최종 설치기와 결과 그래프를 연결했다. C3 모델 SHA와 공식 S7/C 소스를 final_validation_runtime.json에 고정했다.
- 근거: results/final_local_20261209/summary.json, frozen_checks/, 원본 동등성/성능/계획 감사. 단일 안내 docs/final_handoff_20261209.md.
- 최종 전달 파일은 로컬 Git bundle+정확한 patch/overlay+소스 해시+루트 README.md/INSTALL.py이며 기존 압축 파일을 중첩하지 않는다. 별도 작업폴더에서 설치·빌드·검사를 재현해 전달본을 검증한다.
- 다음 실제 단계: 최종 파일 한 번 전달→김재원 CARLA 수집→S1 원인/공식 S7 트리거/최신 S3 목표/전체 성능·충돌·정지 여유 확인→결과표·그래프·시연 영상 확정. 로컬 합격을 실제 시나리오 성공으로 표시하지 않는다.

---

# 잔여 작업 점검·전달 방식 변경 — 2026-12-09

사용자 요청: 중간 파일이 많아 팀원이 혼동할 수 있으므로 현재 남은 작업을 먼저 파악하고, 이용재 쪽 작업을 마친 후 한 번에 전달한다. 앞으로 우선순위별 전달 압축 파일·별도 요청서를 추가 생성하지 않는다. 기존 Downloads 전달본은 과거 스냅샷으로 보존하고 지금 전달하지 않는다. 팀 메시지 발송 없음.

## 현재 점검 기준

작업 경로 /home/jaey/programming-project-troy-final-20261130, 브랜치 feat/yongjae-final-validation-20261130, HEAD726d065903ed53784b4b62f7d2924f071dd297cd 및 현재 미커밋 변경. README의 필수 시나리오/평가 기준과12월9일 검증 기록을 대조했다. 이번 점검에서 Gmail/GitHub/Drive 전체 새 조회나 새 실주행을 수행하지 않았다. 실제 CARLA는 김재원 담당이며 이용재 PC 설치·실행을 다시 선행 조건으로 삼지 않는다.

## 전달 전 남은 준비 — 큰 작업3묶음

1. 6순위 통합 시나리오·평가 보완: 기존 수집기의 F1/S5/S6 실행 선택은 준비되어 있다. F1 고장 주입→감지/MRM/감속 시작/정지 완료의 실제 sim 시각 평가, S5 밤/비/밤+비 및 S6 승합차/버스의 실행 조건·판정표, R1/R2의 시나리오·도로 폭·같은 조건 비교를 묶어 검증한다. 필수 S2/S3의 도로 환경 범위도 README와 대조한다. 원본 주행 전에는 미확인 지표를 채우지 않는다.
2. 7순위 성능·비교 실험 준비: LiDAR 원본830틱에서 계산3틱이50ms 초과(최대58.001ms)한 문제, 전체 인지+판단의50ms 측정 범위와 결과, 제안/AEB/고정서행의 같은 조건 비교와 필요한 격자·반복/시드/회피불가 조건을 정리한다. S3의 접근 급정지와 Baseline A 대비 통과시간+20% 여부, 계획 감속3m/s²·정지 여유2m·관측→제동2틱·검출 재현율 지표도 실제 평가 항목으로 남는다. Fusion 일부 비용이나 bridge 전체 대기 구간을 같은 지표라고 취급하지 않는다.
3. 8순위 최종 정리: 수정된 범위의 통합 회귀, 실행/결과 분석 순서 통일, 적용 소스/파라미터/모델 버전 고정, 결과표·그래프·영상/발표 근거 연결. 이용재 쪽 코드·도구 준비가 끝난 뒤 설치 안내·실행표·검사·소스를 최종 압축 파일1개로 묶는다. 이전 전달용 압축 파일을 여러 개 중첩하지 않는다.

## 이미 진행했지만 실제 완료 판정이 남은 항목

- 1순위: 김재원 PC에서 CARLA 환경·최종 통합본 실행/실제 수집 확인.
- 2순위: 수집·형상/시각 계측·CSV/이벤트/영상 추출은 로컬 검증 완료. 실제 CARLA RPC와 파라미터/recorder 종료/통합 처리시간은 실행 후 검증한다.
- 3순위 S3: 분석·크리프 관련 로컬 준비, 과거 원본 비교 완료. 접근 급정지·학교구역 통과시간 목표와 최신 실행의 감속/여유/충돌 판정은 미완료. 사용자가 완료 판정을 보류했다.
- 4순위 S2/S7: 양보/재출발 로컬 수정과 ROS 검증 완료. 공식 S7 두 번째 출현 최소속도1.0m/s와 실제 크리프 약0.76m/s 조건의 불일치는 최종 조건 검토가 필요하다. 별도0.2m/s trial을 공식 결과와 섞지 않는다. 팀원 CARLA 확인 보류 유지.
- 5순위 S1: 내부 꼭짓점 투영 오류 수정·진단·분석 로컬 준비 완료. 같은 실행의 cloud/TF/route가 없는 과거 S1 정지 원인과 최신 실제 완주는 미확인이다.

## 한 번에 전달한 뒤의 단계

이용재 로컬 준비 완료 → 최종 전달 파일1개 → 김재원 실제 CARLA 수집 → 이용재 결과 분석·필요한 결함 수정 → 최종 발표 자료/리허설. 실제 주행이 필요한 완료 판정은 전달 전에 완료했다고 표시하지 않는다. 코드 수정이 필요한 현장 결함이 나오면 후속 수정이 발생할 수 있다. 지금은 새 전달본·팀원 발송을 수행하지 않고 잔여 작업만 점검했다. 다음 착수는6순위 로컬 통합 준비다.

---

# 5순위 S1 LiDAR 정지 후속 — 2026-12-09

사용자 요청으로 4순위 S2/S7 팀원 CARLA 확인을 보류하고 S1을 진행했다. 실제 S1 실행과 완료 판정은 계속 미확인이다.

- 내부 경로 꼭짓점에서 LiDAR 거리 투영이 차량·Risk와 달랐던 오류를 재현·수정했다. 경로 양 끝 연장과 실제 장애물/센서 누락 정지는 유지했다. 과거 S1 정지 원인으로 확정하지 않았다.
- 경로 끝까지 실제 거리·후보 경과 tick·Zone 요청 사유 진단을 추가했다. CSV에 실제 Zone 요청/ZoneInfo 후보 및 누락·중복을 보존하고, 새 analyze_s1_stop.py로 학교구역 속도·이탈 후 가속·차단/UNKNOWN 구간을 분석한다.
- S1 YAML은 control ef5a29c 원본과 바이트 일치, lane_width4.0 수집 --plan 확인. 원본 S1 CSV689틱 분석에서도 차단178틱·학교 최고29.4192km/h·마지막 target누락이 유지됐다. 같은 실행 cloud/TF/route는 없어 물리 차단 여부와 route_finished를 확정할 수 없다.
- 단위/회귀63개 PASS, ROS S1 4건+Zone deadline6건 PASS(합성 입력). S3 원본830틱 재생에서 후보ID/형상 유지·매 틱 발행·원본 입력 검사는 PASS. 최종 계산3틱이50ms 초과(최대58.001ms), 성능 gate는 FAIL로 보존했다. 발행 지연 최대29.161ms. 성능 완료를 선언하지 않는다.
- 설명 docs/s1_stop_followup_20261209.md, 실제 실행 보류 재개안 docs/handoffs/2026-12-09-jaewon-s1.md, 결과 results/s1_finish_20261209. 원본 MCAP은 /home/jaey/pp_notes/s1_finish_20261209/raw에 보존하고 Git/전달본에서 제외했다.
- 새 전달본 troy-s1-lidar-20261209.tar.gz는 기존 전달본과 별도로 Downloads에 보관한다. 이전 S3/S2/S7 변경을 포함하되 CARLA 확인을 지금 요청/발송하지 않는다.
- 다음 예정: 6순위 F1/S5/S6/R1/R2 통합 준비. S1 실제 원본·완주 확인과50ms 계산 상한은 남은 검증이다. S3 완료 판정 및4순위 CARLA 확인 보류 유지. 커밋·push·팀 메시지 발송 없음.

---

# 4순위 S2 양보 해제 및 S7 — 2026-12-09

사용자 요청으로 3순위 S3 완료 판정을 보류하고4순위로 이동했다. 실제 CARLA는 김재원 담당이며 이용재 쪽 로컬 수정·검증을 수행한다.

- TimedObservationYield의 one-shot 관측 누락, 역행/잘못된 tick 누적, 잘못된 stamp 다음 복구, 경로 변경 후 stale 해제 진단과 남은 ID 사유를 보완했다. 긍정 관측1초 기준·가림 속도 상한·MRM/MRC latch는 유지했다.
- release_evidence/held_track_ids 진단을 추가하고 수집 CSV에 실제 RiskState 결정·critical_track_id·object track IDs를 보존했다.
- analyze_yield_sequence.py로 첫 정지/해제/실제 재출발→두 번째 actor trigger/정지/해제/재출발을 평가한다. actor ID와 track ID를 같다고 가정하지 않는다.
- 공식 S7(min_ego_speed1.0)은 보존했다. 실제 taper 약0.76과의 트리거 조건 충돌을 실제 scenario.update 함수에 합성 actor로 재현했다. 별도0.2m/s 시험 YAML을 준비했으며 최종 채택·공식 판정은 김재원과 조건 검토 후 한다.
- 실제 ROS3건에서 두 아이 양보·재제동, 첫 해제 틱의 다른 아이 유지, 센서 fault latch 유지 확인. 합성 입력이며 차량 운동을 검증한 것은 아니다.
- 설명 docs/yield_restart_20261209.md, 김재원 요청 docs/handoffs/2026-12-09-jaewon-s2-s7.md. 검증 results/yield_restart_20261209.
- 다음: 새 전달본으로 김재원 S2 8m→4.5/14m 원본을 받아 해제 근거·재출발/정지 후 접촉을 평가하고, 공식 S7 및 별도 trial의 실제 두 번째 trigger를 구분해 확인한다.
- 이전 미커밋 작업 보존. GitHub push·PR 댓글·팀 메시지 발송 없음. S3와 S2/S7의 CARLA 완료 판정은 미완료다.

---

# 이용재 S3 감속·크리프 후속 — 2026-12-09

사용자 “다음 우선순위 작업”에 따라 3순위 S3 감속·크리프의 원본 분석과 자동 평가를 진행했다. 실제 CARLA 실행은 김재원 담당이라는 조건을 유지한다.

- 신규 scripts/analyze_s3_motion.py: 접근/크리프/학교구역 gate 보간시간, emergency, 정지 진입·한 틱 급정지, 측정 accel/속도차분 감속 분리. 시간·요청 누락과 미통과 구간은 UNKNOWN.
- scripts/evaluate_final_carla_capture.py에 실제 Risk SpeedRequest의 개수·사유·emergency를 CSV로 보존하고 출력 해시를 추가했다. 기존 전달 패키지의 bag에도 해당 토픽이 있어 이용재 측 재처리가 가능하다.
- 원본 cb1/taper 비교: 접근 emergency12→13틱, 크리프 보간20.592→10.671초, 표본 평균0.395→0.759m/s, |speed|≤0.1 진입25→0회. 서로 다른 과거 실행이며 최신 A/B 실주행 또는 통제된 인과 비교가 아니다.
- 크리프 없는 원본은 gate61m를 통과하지 않아 시간/성공을 생성하지 않았다. 옛 CSV의 시간은 명시적0.05초/틱 가정이며 실제 accel·collision completeness·전면 여유·20% 목표는 미확인.
- taper 원본108882바이트와 Drive MD5를 대조해 /home/jaey/pp_notes/s3_finish_20261209에 보관. 원본을 Git에 추가하지 않았다.
- 최종 검증: S3 분석12개 + 수집기 회귀18개 PASS, 변경 Python5파일 구문·diff 공백 검사 PASS. 원본 archive/CSV SHA256 전후 동일. results/s3_finish_20261209/validation.json 참조.
- 설명 docs/s3_motion_audit_20261209.md, 결과 results/s3_finish_20261209, 그래프 s3_motion_comparison.png.
- 기존 troy-final-capture-20261209.tar.gz는 전달 당시의 동결 자료다. 이번 후속은 로컬 분석 코드이며 원본을 받으면 새 평가기로 분석한다.
- 다음: 김재원의 최신 S3 수집 자료를 받아 같은 실행의 실제 accel·emergency·형상·이벤트를 평가. 자료 대기 중에는 S2 양보 해제/S7의 기존 코드·검증 경계를 확인할 수 있다. 이번 작업은 양보 정책·MRM/MRC latch·크리프 속도·반응시간을 바꾸지 않았다.
- 커밋·push·PR/팀 메시지 발송 없음. 이전 수집·평가 변경을 보존했다.

---

# 이용재 최종 발표 준비 — 2026-12-09 수집·평가 도구

사용자 확인: 이용재 컴퓨터에서는 CARLA를 실행할 수 없다. 실제 환경 확보·통합 버전 적용·CARLA 실행은 김재원 담당이며, 이용재는 2순위 수집·평가 도구부터 진행한다. 12월 17일 발표, 12월 16일 마감이다. 아래 11월 30일 노트북 CARLA 설치 재개 절차는 과거 체크포인트이며 현재 착수 작업이 아니다.

## 작업 위치와 변경

- /home/jaey/programming-project-troy-final-20261130
- feat/yongjae-final-validation-20261130, 기준 HEAD 726d065903ed53784b4b62f7d2924f071dd297cd.
- 시작 시 clean. 이번 변경은 로컬 작업 트리이며 GitHub push·PR 댓글·팀 메시지를 발송하지 않았다.
- 수집기: ros2cli 반환 코드 전파, 실제 노드 파라미터·C3 모델·도로 폭 확인, Humble 중첩 YAML 해제, 비교 방식·custom 시나리오·F1/S5/S6 선택, 원본 topic/QoS·로그·해시 보존, 소유한 프로세스만 정리.
- 브리지: 환경 변수로 선택한 실행에만 같은 틱의 실제 바운딩박스·차량 물리·날씨·단조시계 처리 구간을 파일로 기록. ego_vehicle 역할 사용. 평가 GT는 판단 입력으로 사용하지 않는다.
- 오프라인 평가: ticks.csv/events.json/summary.json, 실제 전면 face와 보행자 bbox 외곽의 평면 최단거리, 정지 후 충돌 이벤트, 완주·누락·처리시간 확인.
- 영상: 원본 timestamp 인덱스와 RGB/BGR/행 padding 지원, F1 카메라 누락은 표시용 검은 프레임으로 구분.
- 김재원 요청서: docs/handoffs/2026-12-09-jaewon-final-capture.md.
- 설명: docs/final_capture_tools_20261209.md.

## 실제 검증

- 도구 검사 18개 PASS. 실제 ROS CDR SQLite bag을 생성해 누락·이벤트·해시 거부·영상 인코딩과 재생 프레임 수를 확인했다. 시뮬레이션 주행은 하지 않았다.
- 변경 Python 7파일 구문 검사 PASS.
- 기존 share_20261111_replay.tar의 closed_s2_d14_aeb_replay_det 원본627틱(4212..4838)을 읽기 전용 추출했다.
- 원본의 JSON String 진단 토픽도 추출되며, 마지막 target 미기록4838과 기존 collision4424를 숨기지 않았다.
- 원본 카메라627프레임 MP4 생성·재생 프레임 수 확인. 경로 /home/jaey/pp_notes/final_capture_tools_20261209/original_camera.mp4.
- 원본 MCAP SHA256 8d550b4d1793ad1ae0f7dfbb591e8f83ce04277576459497dc4cc3e03b0c0a92, 검사 전후 동일.
- 같은 실행의 신규 형상/전체 처리시간이 없는 과거 bag의 두 지표는 UNKNOWN이다.
- 검증 로그/해시: results/final_capture_tools_20261209/validation.json, tests.log, original_bag_extraction.json.

## 다음 단계

김재원에게 요청서와 troy-final-capture-20261209.tar.gz/.sha256을 전달한다. 전달 패키지는 기준 Git bundle+이번 tracked diff+신규 파일 overlay로 구성되며 기존 연구실 작업본과 별도 폴더에 설치한다. 패키지 생성 뒤 clone/apply/overlay/소스 checksum/--plan을 로컬에서 확인한다.

김재원의 실제 수집 자료를 받으면 capture.json과 bridge_evaluation.jsonl의 실행ID·시나리오/소스 해시·tick/stamp를 대조하고 S3→S2→S7 순서로 평가한다. 실제 RPC 형상·파라미터·recorder flush와 폐루프 성능은 아직 검증하지 않았다. 자동 시나리오 합격/충돌 로그 완전성은 선언하지 않는다.

처리시간은 world.tick 반환 후 센서 대기 시작부터 제어 적용 종료까지 같은 브리지 PID의 monotonic_ns 구간이며 CPU 계산시간이 아니다. S3 시간 증가율·계획 감속만의 최대값·관측→제동·F1 반응 시간·S7 전체 성공 판정은 실제 자료와 단계별 평가로 이어간다.

---

# 이용재 최종 발표 준비 — 2026-11-30 중단 체크포인트

최종 발표: **2026-12-17**. 사용자 `$troy-work 중단 후 커밋` 요청으로 신규 구현과 장시간 시험을 중단했다. **실제 CARLA 실행 0회**이며 S3·S2·S7 통과 또는 실패를 판정할 측정값은 없다. 이번 커밋은 미완성 실행 준비 WIP다. Push·PR 게시·병합은 하지 않았다.

## 작업 위치와 보존

- 작업 경로: `/home/jaey/programming-project-troy-final-20261130`
- 브랜치: `feat/yongjae-final-validation-20261130`
- 부모 HEAD: `419b3cc4ffa2a0f4a2f4e6718e2c634d417f77c3` (11/28 Fusion 최적화 체크포인트).
- 체크포인트 SHA: `git log -1 --format=%H -- docs/progress/yongjae.md`로 확인한다.
- 기존 closeout worktree는 clean을 유지했다. `programming-project-troy-reclone-20261117`의 미커밋 세 파일(`check_presentation_ros.py`, `prepare_isolated_integration.py`, `presentation_baseline.json`)과 기존 원본 작업본을 보존했다. 보존 상태와 diff 해시는 `results/final_validation_20261130/checkpoint.json`에 있다.

## 확인과 완료한 준비

현재 원격을 `git ls-remote`로 확인했다. control `ef5a29c7d65f34c6b2ca56e3decba2bac043d9ed`, 이용재 원격 `d3037b5121fcc2ad847603a21c8b3d414bd20d95`로 로컬 추적 정보와 일치했다. `origin/feat/jaewon-control:docs/commit_map_20261116.md`와 소스를 대조했다. 예전 c322bd0→b9975a4, 13c625d→dddc7a4, cb15635→e4673b7이다.

최신 체크포인트는 A `occlusion_preview`(c616273)와 B `occlusion_envelope_tolerance`(af6710e)를 이미 포함한다. 김재원의 taper는 기존 실행 bridge에는 없어서 별도 worktree에 현재 control SHA의 bridge·detector·제공자·S2 4.5/8/14m·S3·S7 시나리오를 가져왔다. 기존 보호 integ.launch/context/risk_ctx/fusion_ctx는 현재 control의 원본 바이트다. `s2.launch.py`와 `presentation_trial.launch.py`에는 `cap_guard_taper`와 `carla_pythonapi` 선택을 추가했으며 실제 파라미터 적용은 아직 검증하지 않았다. 기본 taper는 0.0을 유지한다.

Gmail 프로젝트 알림을 조회하고 [PR #3](https://github.com/yjl78963/programming-project-troy/pull/3)의 전체 코멘트와 리뷰를 확인했다. 최신 팀 요청의 실제 작성자는 `kkjjww62`, [S3 요청](https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6916006715)이다. 마지막 코멘트는 이용재의 B 결과 보고이며 새 팀 요청을 발견하지 못했다. 정식 리뷰는 0개다. Gmail 첫 8건의 검색 결과를 읽었고 더 오래된 알림 페이지는 이번에 추가 조회하지 않았다.

Drive `gdrive:pp_share`와 `pp_runs`를 지정된 config/shared-with-me로 조회했다. 최신 관련 파일은 `integ/closed_s3_prop_taper.csv`(108882B, 11/16 21:03:56 KST), 원본 `integ/share_20261111_replay.tar`(4748974080B), CSV archive(1146363B)다. 새 S3/S2/S7 주행 자료는 목록에서 발견하지 못했다. 과거 bag 재생 결과를 실제 새 CARLA 결과로 사용하지 않는다.

## 환경 확보와 중단 상태

호스트 읽기 검사에서 GTX1650Ti/4096MiB/driver580.178.04가 정상이다. 샌드박스 안의 nvidia-smi 실패는 실제 호스트 GPU 부재가 아니었다. CARLA 서버 설치·프로세스·RPC2000 포트는 없었다. 공식 패키지 HEAD는 HTTP200, 8386636048B, Accept-Ranges bytes를 반환했다.

기존 검증 설치기를 사용했다. 과거 참조 bc99becc→현재 fb0bead0의 GPU preparer 바이트 SHA256은 모두 `43659de777ba38b58057bae2b659a7686eb2a3266559b2384d8055ebe23e9811`로 같았고, 설치기 자체도 해당 참조 SHA 변경 외에는 바이트가 동일함을 확인했다. 기존 저장소를 수정하지 않고 `/home/jaey/pp_notes/final_validation_20261130/prepare_carla_server_verified_legacy.py`에 보관했다.

1. 필수 libomp5 부재로 사전 점검 실패.
2. 시스템 설치 시도는 sudo 비밀번호 필요로 실패(패키지 변경 없음).
3. 공식 Ubuntu libomp5/libomp5-14 deb를 작업 전용 경로에 추출하고 libomp.so 링크를 생성했다. `LD_LIBRARY_PATH`와 `LIBRARY_PATH`로 사용하면 런타임 검사를 통과했다.
4. 설치기 Python urllib 다운로드는 HTTP403으로 실패했다.
5. curl 다운로드는 진행됐으나 사용자 중단으로 PID11235에 SIGINT, exit130. 부분 파일 **6501986304B**를 보존했고 세션 작업 프로세스는 남지 않았다. 서버는 아직 시작하지 않았다.

원본 실패 보고서와 runtime log는 `results/final_validation_20261130/`에 복사했다. 다운로드 파일·deb·빌드·인증정보는 Git에서 제외했다.

## 검증 결과와 미완성 부분

- 새 worktree `colcon build --symlink-install --base-paths src --event-handlers console_cohesion+`: **8패키지 성공, 37.3초**. Python 패키지 실행 shebang은 GPU venv Python을 사용한다. 원본 빌드 로그: `log/latest_build/`.
- `scripts/run_final_carla_validation.py`의 `py_compile` 통과. tracked diff 공백 검사 통과.
- 새 ROS·launch 회귀 및 실제 live parameter dump: **미실행**.
- S3 접근 envelope emergency, 감속, 크리프 반복, 가림·스쿨존 시간, 제한속도, route_finished: **측정값 없음**.
- S2 4.5/8/14m 충돌·중심거리·범퍼 외곽 여유·정지 이후 접촉: **측정값 없음**.
- S7 첫 보행자 후 재출발·두 번째 재제동: **미실행**. 양보 해제 코드 변경 없음. MRM/MRC latch 변경 없음.

새 수집기는 원본 bag·live parameters·RPC 평가 형상·물리·날씨를 저장하고 자신이 시작한 stack/recorder만 정리하도록 초안 작성했다. **실행 전 반드시 수정할 알려진 문제:**

- RPC ego 역할을 `'ego'`로 찾지만 현재 bridge는 `'ego_vehicle'`를 사용한다. 그대로면 물리 캡처 검증이 실패한다.
- Python `-c` ros2cli wrapper에서 `main()` 반환 코드를 `SystemExit`로 전파해야 한다.
- ticks CSV·이벤트 평가·실제 범퍼와 보행자 외곽의 형상 거리 계산·영상 exporter는 아직 없다. 수집기 manifest의 경로는 예정 경로이며 실제 산출물이 아니다.
- 통합 source의 live parameter 적용, scenario/seed/날씨/차량 물리/제어 조건 일치, 충돌 센서와 정지 후 이벤트 관찰을 확인해야 한다.

기존 유효한 Fusion 원본 627프레임/39필드 동등성 및 로컬 성능 결과는 변경 영향이 없으면 재사용한다. 이번 작업은 Fusion 논리를 수정하지 않았다. 모든 검증은 원본 체크포인트 범위를 넘겨 해석하지 않는다.

## 재개 첫 명령과 순서

```bash
curl --fail --location --retry 2 --continue-at - --max-time 1200 --output /home/jaey/pp_notes/final_validation_20261130/CARLA_0.9.15.tar.gz https://downloads.carlasim.com/Linux/CARLA_0.9.15.tar.gz
```

완전 다운로드 크기와 gzip CRC를 확인한 뒤, 다음으로 서버 설치·Town02+C3 GPU smoke를 수행한다. 로컬 런타임과 GPU 보고서를 유지한다.

```bash
cd /home/jaey/programming-project-troy
export LD_LIBRARY_PATH=/home/jaey/pp_notes/final_validation_20261130/runtime_libs/extracted/usr/lib/llvm-14/lib:${LD_LIBRARY_PATH:-}
export LIBRARY_PATH=/home/jaey/pp_notes/final_validation_20261130/runtime_libs/extracted/usr/lib/llvm-14/lib:${LIBRARY_PATH:-}
/usr/bin/python3 -B /home/jaey/pp_notes/final_validation_20261130/prepare_carla_server_verified_legacy.py --gpu-report-sha256 8310ea7c79a79363e92684793dd20039a0679434689d6d363b58da17225b2d10 --archive /home/jaey/pp_notes/final_validation_20261130/CARLA_0.9.15.tar.gz
```

설치기는 smoke 후 자신이 시작한 서버를 종료하므로 실제 주행 전에 생성된 `start_server_low.sh`와 Town10 로딩을 확인한다. 수집기와 평가기를 완성하고 관련 회귀를 통과한 뒤 기능 단위 커밋을 남긴다. 실제 주행 시:

```bash
cd /home/jaey/programming-project-troy-final-20261130
source /opt/ros/humble/setup.bash
source install/setup.bash
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
# 아직 실행 금지: 위 수집기 미완성 항목부터 수정·검증해야 한다.
/home/jaey/pp_venvs/detector_gpu_aeb_5pcikvjt/bin/python scripts/run_final_carla_validation.py --case s3_baseline --output /home/jaey/pp_notes/final_validation_20261130/s3_baseline_01 --carla-root <설치된_package_경로>
```

순서는 S3 baseline/latest(같은 C3/conf0.7/half=false/seed1/realtime0.1/1m/s, A+B+taper만 비교 선택) → 실패 분석·영향 시험 재실행 → S2 4.5/8/14m → 선행 통과 뒤 양보·재관측 정책과 S7이다. GT는 평가 전용으로만 쓴다. MRM/MRC는 일반 양보 정지와 구분하고 운영자 리셋 없이 자동 해제하지 않는다. 최종 커밋·push·PR 정책은 **로컬 커밋만**이다.

최종 검사 원본 전체는 `/home/jaey/pp_notes/team_20261215/release_checks_full`에 보존했다. Git에는 원래 validation/source hashes·작은 로그·관측 배열을 제외한 ROS 요약과 원본SHA만 넣었다.
