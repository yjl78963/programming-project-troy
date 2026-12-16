# rules13 후속 — 장기 정지 미해결, 정상 측정 보존 수정

**버스290·S2·보도 아이11명은 미완주/미해결. main 통합 보류, 상대 리뷰 필요.** PR5는 관측 보류에서 Risk 침묵에 의한 영구 latch를 막았지만, 지속 위치 불확정에서 주행을 복구하지 못했다. 이번 후속도 안전한 객체 제외를 입증한 변경이 아니다. 12/17 발표에서는 이 한계를 명시한다.

## 기준과 무결성

- 시험 당시 PR5 `c798a9edc42e35123fc4adbf4b2a21eadbbdd67e`, 결합본 `7da9a8a6fdd4617bf7355c7f5423409b5039a135`.
- 현재 원격 PR5도 c798a9e, open Draft. 팀원 최신은 **9537953**, 시험 이후 c916678/804c975/1ff7310/9537953의 도로 소품·표시 변경이 있다. 시험 당시 ce168e4/62e6dd9를 최신이라고 쓰지 않는다.
- `pp_share/pp_runs/integ/rules13_pr5b_20261216` 소형113MiB 수신. 로컬 `/home/jaey/pp_notes/rules13_20261216/received`에 원본 보존. [재현 분석기](../scripts/analyze_rules13.py), [분석 JSON](../results/rules13_20261216/lab_analysis.json).
- 7실행 각각 capture의 **소스287파일 전부**가 시험 SHA의 Git blob SHA256과 일치. scenario·bridge·CSV·event 해시, run ID, tick/stamp 전체 범위와 summary 표본수·p95를 대조했다. C3 기록 SHA `ef2e6fe4712e7d8cf3b3f1d1a02fc4f1e477845d972452670aecbb89aed98c41`, conf .7/half false. 실제 모델 파일 자체는 수신하지 않았으므로 모델 바이트 재해시는 하지 않았다.
- 원본 bag은 공유 목록에 없고 연구실 외장 `pp_archive/2026-12_bags/rules13_pr5b_20261216/<case>/bag` 대기. 이 호스트에는 외장 mount가 없으며 기존 지침의 이용재 PC CARLA 미실행 조건을 유지했다. 새 센서 재생0회, 새 CARLA0회. 디스크 약101GiB 여유, 기존 bag/로그 삭제 없음.
- 현재 root/상위/관련 하위에 AGENTS.md 없음. README 11절과 사용자가 지정한12/14 협업 방침의 보존 기록, 이번 명시 지시를 적용. 기존 dirty PR5 검토 작업본은 수정하지 않고 새 worktree에서 진행했다.

## 확인된 원인과 미확정 부분

버스 lap290_a 최종 정지2372..5161은2790틱 모두 WITHHELD/속도0/READY, DEPTH_SPREAD2762·깊이불일치28틱이다. 사람 박스 중앙값은 `[750.96,364.14,767.58,418.09]`, 약16.60×53.94px, 점수 .7271, 인접 프레임 best IoU 중앙값 .9784로 같은 영상 부위가 거의 지속 검출된다. 평가 GT와 IoU .5 이상 일치0/2790이다. **버스 표면/배경 오검출이라는 가설과 맞지만, RGB·투영점 없이 표면을 특정하거나 실제 사람 가능성을 온라인에서 배제할 수 없다.**

lap290_b의 연구실 보고43781..46490은2710틱이며 DEPTH_SPREAD1593, EMPTY_DETECTIONS1105, gap hold6, 깊이불일치5, 점부족1이다. 박스는 약16.06×54.09px/점수 .7141 중앙값이다. 분석기의 `final_stationary_suffix`는 `abs(speed)<=.1`로 정의해43598부터2893틱을 포함한다. 버스3초 대기도 포함되므로 보고의2710틱과 혼동하지 않는다. healthy20~21/40·tail1/3은 복귀 조건 부족이며 버스 PASS만으로 이 조건을 해제할 수 없다.

| 진단 | 현재 코드에서 뜻하는 실패 | 이 자료만으로 알 수 없는 것 |
|---|---|---|
| DEPTH_SPREAD_TOO_LARGE | 투영 박스의 독점·고유 지상점 중 유효 클러스터1개의 깊이폭이 .5m 초과. 연결점 간격 .75m 이하는 같은 군집이므로 긴 표면도 한 군집이 될 수 있음 | 실제 점수·분포·버스/배경 소속·실제 사람 |
| LIDAR_DEPTH_DISAGREEMENT | LiDAR 중앙 깊이와 박스 하단+평지 가정의 광선 깊이가 .5m 넘게 불일치 | 박스 발 위치 오류·도로 경사·잘못된 표면·자세/센서 시각 오차 중 원인 |
| INSUFFICIENT_POINTS | 범위·높이·시야·중복 제거·박스 소유권 검사 뒤 최소3점 군집 부족 | 희소성/가림/박스 오류의 구분 |
| TRUNCATED_BOX | 거리 지지가 있어도 잘린 박스라 발/위치를 확정하지 못함 | 화면 밖 몸체와 깊이의 가능한 범위·경로 위험 제외 |

이 이유들은 정상 입력의 **위치 불확정**이다. 실제 입력 미수신·TF/헤더 오류·deadline 실패는 별도 경로다. 같은 tick/stamp의 검증을 거쳤다는 사실이 실제 센서 정렬의 오차0을 증명하지는 않는다.

S2 정지 구간767/627개 박스는 x_min=0이며 **전부 평가 GT IoU≥.5**다. 보도 아이 마지막391틱의614개 박스도 전부 평가 GT IoU≥.5다. 이들은 검출 자체가 허위라고 일괄 처리할 수 없다. S2 held ID1이 유지되며 raw 속도·마지막 신뢰 관측의 정밀 위치/품질·현재 가능한 위치 구간은 CSV에 없다. 기록된 `tracks`의 반올림 좌표/히트 수만으로 경로 밖 인증을 만들지 않았다. 오래된 anchor·단일 방위·잘림·대기 시간·버스 검출만으로 위험 제외/held 해제를 하지 않는다. GT는 오프라인 분석 전용이다.

rules10/13의 버스·S2·S6 scenario/C3/주요 capture_settings는 같다. 최종 정지창의 박스 출현률은 lap_a **20.0%→100%**, lap_b **23.3%→56.4%**다. lap_a 정지 s는276.20~276.21→277.040~277.041, 박스 x_min 중앙값741.48→750.96으로 달라졌다. 복귀 gate와 event-driven 처리·팀원 dressing 소스가 변경됐으며 폐루프의 정지 자세와 후속 영상이 동일하지 않다. lap_b는 s가 비슷해도 점수 .7054→.7141, 출현 빈도가 다르다. 임계값 .7 근방 변동/렌더·자세 차이는 가설이며 인과 원인 미확정이다. 원래 lap YAML에는 school_dressing이 없어 새 소품 변경을 원인으로 단정하지 않는다. **과거 gate만의2.75초 계산을 철회할 성공 주장은 없으며, 이번 폐루프에서 재현되지 않았음을 확인했다.**

## 최소 수정과 보호 조건

`PartialPositionFusion`은 기존에 DEPTH_SPREAD/TRUNCATED가 하나라도 있으면 같은 프레임의 정상 측정도 tracker에 반영하지 않았다. 이번에는 그 두 오류를 `WITHHELD_ONLY`로 분리한다.

1. 현재 검증된 다른 객체의 진단 3D 측정은 tracker/anchor에 유지한다.
2. 해당 실패 박스는 anchor가 영상 위치와 맞더라도 연결하지 않는다. stale 위치/0속도 가설로 안전 인증을 만들지 않는다.
3. 하나라도 있으면 `UNLOCALIZED_DETECTIONS_WITHHELD`, ObjectArray 미발행/속도0 유지. 후속 짧은 빈 검출도 기존 gap budget 안에서는 보류한다.
4. `withheld_only_box_indices` 진단을 추가한다. 기존 `excluded_unlocalized_boxes`는 **발행에서 제외되어 전체 보류한 박스**이며 안전 제외 인증이 아니다.
5. 실제 입력 오류는 기존 실패 경로. 복귀50/.8/3/2.45/.1, held ID·다른 보행자·재진입·Health·estop·충돌·MRM/MRC/운영자 리셋은 기존 보호를 유지한다. params/pp_msgs/WITHHELD의 위험 계약 변경 없음.

이 수정은 정상 객체 기억을 잃는 부수 문제만 보완한다. 버스/잘린 박스/아이의 장기 정지 해결이나 지연 개선이라고 주장하지 않는다. 합성 경로 밖 사례도 현재 위치·속도가 신뢰되는 경우의 기존 회귀이며, 불확실 잘린 경로 밖 박스를 제외해 통과시킨 시험은 없다. 가능한 이동 범위와 현재 경로 분리를 증명할 자료가 없으면 계속 정지한다.

## 실행한 검증

[검증 영수증](../results/rules13_20261216/verification.json)에 소스/결과 해시와 명령을 보존한다.

- 시험 결합본 기반8패키지 빌드34.6초. 최종 `checks_frozen` 19검사, Python620건·기존 합성ROS36사례 PASS.
- 신규 혼합 정상/실패 객체 보존, 맞는 anchor로도 실패 박스 자동연결 금지, 짧은 빈 검출 보류, 거의 연속 보류/정상20/50 미복귀 포함.
- 기본/Presentation 및 실제 팀원 rule_risk의 보류 ROS 각18사례 PASS. 실제 위험·횡단/다중객체/소실·ID변경·재진입은 기존 core/ROS 회귀 포함. 손실11틱 latch, 잘못된/상충 헤더, 과거·중복 tick, 이동중 복귀, 충돌·Health·estop 우선 보호 확인.
- 실제 PartialFusion→PresentationRisk→Health/Zone→Supervisor의 spread16틱, PartialFusion→rule_risk 경로의 truncated16틱 PASS. 타이머를 중지하고 현재 센서 도착으로 처리, 정상 객체 anchor 갱신·전체WITHHELD·속도0·비래치 확인. 기본 Risk 클래스 자체의 명시 보류 처리는 별도 terminal 진단 합성검사다.
- 최신9537953에 시험7da9a8a를 별도 결합한 `test/yongjae-rules13-latest-20261216`/87fd6b5는 **충돌0**, 수정4파일 바이트 일치.8패키지33.4초, 규칙 경로 spread/truncated 각16틱·규칙코어 전체 PASS. 합성 입력이므로 실제중앙차량·C3 주행 성공을 뜻하지 않는다.
- 첫 신규 단위시험은 fixture 박스가 점 하나를 밖으로 잘라 INSUFFICIENT_POINTS가 나왔고, 의도한 깊이폭을 덮도록 fixture를 바로잡았다. `checks_release`는 실행 중 분석기 수정으로 `SOURCE_CHANGED_DURING_CHECKS` 거부, 코드검사 실패와 구분하고 동결 후 재실행했다. 최초 로그는 pp_notes에 보존.
- 원본 센서 재융합·새 CARLA·수정 후 실제50ms 측정 **미실행**. 아래 연구실 결과는 수정 전 rules13 기록이다.

| rules13 기록 | 완주 판정 | 유지할 사실 |
|---|---|---|
| 원래 버스290 두 번 | 실패 | READY/LATCH0이지만 장기 정지 |
| S2 규칙끔/켬 | 실패 | s53.5 정지·미출발 |
| S6 | 기록상 완주 | 46.55초·버스3초·통과최대2.30m/s |
| 소품 전용 | 기록상 완주 | 99.95초·감속p95 1.80m/s² |
| 아이11명 | 실패 | 4000틱·s187.7, 정지/재출발 반복 |
| 시작점 옆 아이 | 미실행 | 연구실 디스크 부족, 별도 새 시험 필요 |

전체 기록 충돌 관측0·스쿨존 초과0은 확인했으나 미완주를 성공으로 세지 않는다. 소품 전용/이동 버스 시나리오를 원래 문제 해결로 사용하지 않는다.

## 지연

모두 같은 브리지 PID의 monotonic_ns 기준 **센서 발행 직전→같은 tick 명령 수신 직후** PJ다. sensor wait/control apply는 제외, 직렬 발행·변환/visibility와 발행 후 명령 대기를 포함한다. rules10과13 모두 node timing off. 따라서 JSONL node span 부하를 증가 원인으로 지목할 근거가 없다. C3/Fusion/Risk 각각의 병목은 미계측이다.

| 실행 | 평균 | p50 | p95 | 최대 | >50ms율 |
|---|---:|---:|---:|---:|---:|
| lap290_a |70.090|74.656|87.584|115.510|77.175%|
| lap290_b |66.673|70.187|83.115|148.857|77.550%|
| S2끔 |60.831|61.384|72.662|103.447|85.333%|
| S2켬 |68.717|70.517|81.984|156.422|90.667%|
| S6 |58.896|59.705|77.113|97.582|62.339%|
| 소품 |50.195|46.639|66.511|90.287|32.300%|
| 아이 |54.163|54.706|64.103|92.399|77.775%|

단위ms. p95는 기존 평가기 nearest-rank, p50과 분석기 나머지 분포는 선형 보간이다. 같은 데이터도 소수점/p95 산식 때문에 차이가 날 수 있어 JSON에 두 정의를 명시했다. 모든 실행 PJ 측정 전틱 확보·target/command 누락0, Risk 요청 미기록은 각 실행 첫틱1개씩이며 이후 장기 정지에서 요청 침묵이 아니다. `detection_count`는 검출 ROS 메시지 수이지 박스 수가 아니므로 빈 검출은 predictions_json과 함께 구분한다.

rules10→13 p95는 lap_a84.485→87.584, lap_b86.983→83.115, S2끔77.110→72.662, 켬88.206→81.984, S6 83.451→77.113ms. 입력/자세/실행 부하가 달라 즉시drain의 인과 개선량으로 부르지 않는다. rules13 lap_a 발행/변환/visibility p95 33.639ms, 이후 명령 p95 56.917ms (각 p95 합산금지). 타이머/복사 등 추가 최적화는 비용 근거가 부족해 이번에는 넣지 않았다. 수정 후50ms 달성 미확인.

동일 최종 커밋·원본scenario·C3·seed·맵·렌더 설정·rate에서 `unset TROY_PIPELINE_TIMING_DIR`와 `export TROY_PIPELINE_TIMING_DIR=enabled`를 **별도 on/off batch**로 비교한다. 상태 gate 시험과 혼합하지 말고 실제 노드 span 파일 생성/누락도 확인한다. 기존 캡처 렌더품질은 unknown/RPC 미검증이므로 Epic이라고 가정하지 않는다.

## 원본과 연구실 재시험 요청

각 case의 원본bag SHA는 분석JSON `raw_request.bag_sha256`에 있다. 아래는 최소 연속 입력 요청이며 앞선 추적/횡단 이력 복구가 필요하면 첫 검출부터 더 앞 구간도 포함한다.

| case | 요청 tick 범위 | 목적 |
|---|---|---|
| lap290_a |2292..5161|버스 접근/정지~지속 오검출 전체|
| lap290_b |43518..46490|버스 대기 포함·보고 실패43781 이후·간헐 빈 검출|
| S2끔 |84596..85442|잘림 전 신뢰 위치/속도→지속 잘림|
| S2켬 |94266..94972|동일, rule 영향 분리|
| 아이 |136060..136530|마지막 정상~지속 불일치/희소점|
| S6/소품 |전체|완주 회귀와 지연 비교|

필수 원본은 이미지·CameraInfo·LiDAR·C3 Detection2DArray·ego·clock·현재TF와 초기tf_static·route/zones다. objects/fusion_status/risk/risk_status/speed_requests/rule_status/health/mode/supervisor_response_grace/target_speed/cmd/events/fault도 같은 구간에 보존한다. 상세 토픽은 JSON의 raw_request.topics. GT는 별도 평가 전용. scenario·설정 dump·capture·모델SHA를 함께 유지한다. 이미지 박스와 독점/공유 투영점, 필터 전후 수·depth cluster별 수/중앙/최소최대, 발 광선 깊이, 실제 ego자세와 원본 sensor frame/stamp를 대조해야 버스 표면/배경·실제 사람을 구분할 수 있다.

기존 raw 재생기는 header 정렬로 Fusion/AEB를 재계산하며 **기본Risk/rule_risk 전체 재생기가 아니다**. 다음 명령을 전체 주행 재시험으로 보고하지 않는다.

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export PYTHONDONTWRITEBYTECODE=1 ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=97
/usr/bin/python3 -B scripts/replay_full_sensor_bag.py \
  --bag /실제마운트/pp_archive/2026-12_bags/rules13_pr5b_20261216/lap290_a/bag \
  --mode aeb --working-tree --stopped-hold-audit \
  --output-root "$HOME/pp_final_runs/rules13_followup_raw_01"
```

새 CARLA batch는 ①원래bus290 lap2회 ②S2 rule끔/켬 ③S6 ④소품/아이11명 순서. 원래 종료조건/seed/YAML 바이트를 유지한다. 시작점 옆 아이는 **연구실** `df -h`와 최대예상bag 크기 여유 확인 뒤 별도 진행, 기존 자료 임의삭제 금지. 이번 수정만으로 통과를 예상하지 말고 필요 원본 확보를 우선한다. 완주·실제재출발·충돌·스쿨존초과·감속·응답누락·지연을 함께 판정한다.

새 폴더에서 이 브랜치를 clone/build한 뒤 다음처럼 저장 scenario로 실행한다(기존 설치/C3는 lab_team_fix 안내). 원래버스는 최신Git의 s362 YAML을 쓰지 않는다.

```bash
/usr/bin/python3 -B scripts/run_rule_capture.py --case custom \
  --scenario /보존한/rules13_pr5b_20261216/lap290_a/scenario.yaml \
  --method proposed --profile latest --half false --realtime-rate .1 \
  --lane-width 3.5 --left-lanes 1 --right-lanes 0 --rule-stops true \
  --output "$HOME/pp_final_runs/rules13_followup_01/lap290_a" --carla-root "$HOME/carla"
```

S2는 해당 저장scenario로 rule-stops false/true와 별도 출력, S6는 저장scenario/left0/right1, 소품/아이도 각 저장scenario를 사용한다. live risk dump에서50/.8/3/2.45/.1, C3 SHA와 actual source HEAD를 다시 확인한다. 소스 수정·버스 이동·종료조건 변경 실험은 별도 표시한다.

## 통합과 재개

[후속 Draft PR #6](https://github.com/yjl78963/programming-project-troy/pull/6)은 시험 결합본 `test/jaewon-pr5-combined`을 base로 분리해 이번 코드/분석/문서만 리뷰한다. PR5 head를 덮어쓰지 않는다. main에는 선행final-validation85cb880이 없고 PR3은 미병합닫힘, PR4 base=85cb880, PR5 base=PR4/c06f752의 stacked Draft다. 따라서 향후 순서는 **선행85cb880 리뷰→PR4→PR5/c798a9e→팀원 최신9537953→이번 최소 수정**이며 이번 PR base는 주행시험 결합 기준일 뿐 main 채택 승인이 아니다.

기존 bridge 계측과 `_maybe_lane_change(stamp, frame)` 충돌은7da9a8a에서 해결된 상태이고, 최신팀원과 별도 실제merge는 충돌없었다. 새 후속은 partial core/test·분석도구/문서만 변경한다. 현재 main 통합 권고는 보류, PR5 잠금 방지 효과는 인정하되 지속정지/미완주/50ms 미달을 남긴다. 최종 병합은 상대 리뷰로 결정하고 자동병합하지 않는다.

재개:

```bash
cd /home/jaey/programming-project-troy-rules13-20261216
git status --short --branch
git rev-parse HEAD
/usr/bin/python3 -B scripts/analyze_rules13.py \
  --root /home/jaey/pp_notes/rules13_20261216/received \
  --rules10 /home/jaey/pp_notes/pr5_revision_20261215/rules10 \
  --output /home/jaey/pp_notes/rules13_20261216/analysis_resume_01.json
```

다음은 연구실 원본 요청 구간 확보→실제 투영/깊이/자세 대조→정당화할 수 있는 객체별 제외 기준 검토다. 그 전에는 장기 정지를 해결됐다고 바꾸지 않는다.

전체 검증 로그/합성 fixture는 [pp_share 검증 압축](https://drive.google.com/file/d/1IZZKLARoV6aHvHM9haCAnl1A9Etgkugd/view?usp=drivesdk)에 보존했다. 174309B, SHA256 `c7a455b5f48f841f4def39624dc10a067b73ed2a1aa3340e5bc0919b0182893a`, 원격 readback 일치·shared=true 확인. rclone은쓰기scope403으로실패했으나 연결Drive도구로 같은목적지에업로드완료했다. 구현커밋8a0d700, 게시영수증추가커밋은진행기록locator/현재HEAD로확인한다.


## 원본 분석 준비 재개

이전에 제안만 했던 박스별 투영·군집 추출 도구를 구현했다. [원본 분석 실행 안내](rules13_raw_support_audit_20261216.md)와 results/rules13_20261216/support_audit의 대표tick 계획·합성검증을 따른다. 실제rules13원본미확보/분석0·장기정지미해결 판정은 그대로다. 온라인코드변경없이24신규+74기존script검사98건과CLI합성MCAP출력 검증을 완료했다.
