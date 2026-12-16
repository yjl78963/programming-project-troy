# SSD 원본 재생 후속 — 통과본 아님

**최신 확정 결과:** [13166a5 최종8종·회귀 복구·지연·재개](rules15_continuation_closeout_20261216.md). 이전 단계 수치는 해당 소스 당시 결과다.

최신 후속은 [현재 측정 연속성 보완과 재검증](rules15_lidar_continuation_20261216.md)을 따른다. 이 문서의 이전 실패·환경 기록은 해당 버전 당시 결과다.

현재 객체별 정책은 원래 장기 정지를 해결하지 못했다. 검증된 위치 오차·대응 계약이 없어 B 이동 허용은 비활성이고, 신원 없는 C에는 긍정적 해제 근거가 없다. 시간/정상 비율로 이 위험을 지우지 않았다. 따라서 이 브랜치를 연구실 재시험용 통과본으로 전달하지 않는다. 정책 설계는 [기존 문서](rules15_object_policy_20261216.md), 이번 진행은 [체크포인트](progress/rules15_ssd_replay_20261216.md)를 따른다.

## 입력과 재계산 범위

실제 확인한 장치는 exFAT PP_BAGS /dev/sda1, 마운트 `/media/jaey/PP_BAGS`, 옵션 ro다. rules13/rules15의 케이스별 원본 MCAP·metadata·capture·설정을 그대로 읽고 결과와 CDR 인덱스는 Linux `/home/jaey/pp_notes/rules15_object_replay_20261216`에 저장했다. 원본 전체 복사/새 Drive 업로드 없음.

C3 실제 파일 SHA256은 `ef2e6fe4712e7d8cf3b3f1d1a02fc4f1e477845d972452670aecbb89aed98c41`로 두 시험군 capture와 일치한다. conf .7/half false/seed1, 원래 실주행 배속 .1이다. rule 모델 실물 SHA는 `0116f2280ffc79fb9550bf7d293dede2072322e54ec17a71dff86220efd1fad6`이며 과거 capture에는 이 모델 해시가 없다. 각14 capture의 관련 소스127파일을 시험 SHA Git blob과 비교해 불일치0을 확인했다. 대응하는 rules13/15 시나리오 바이트도 같았다.

재생은 원본 시작부터 전체 인과 prefix의 clock·ego·RGB·CameraInfo·LiDAR·TF·C3 검출·route/zones를 실제 Fusion/Zone/Health/Risk/Supervisor 노드에 재입력했다. C3 기록 검출을 재사용하며 추론을 다시 하지 않았다. GT·옛 objects/Risk/target/control은 입력이 아니다. 헤더별 정렬 재생이며 원래 DDS 도착 지연은 재현하지 않는다. ROS sim time을 원본 stamp로 진행하고 각 프로세스는 새 노드 상태로 초기화했다. 전후 코드 비교는 같은 bag SHA·프로필 SHA·읽기 전용 인덱스로 수행한다.

모든 원본에 rule_detections가 없고 Fusion/Health runtime 덤프도 없다. 따라서 재구성 ground z=0/feet margin2와 선언 프로필을 사용한 진단이다. 규칙 켬 사례의 base-Risk-only는 전체 rule_risk 재계산이 아니다. 이전 규칙 출력을 새 판단처럼 넣지 않았다. 원본 조건 검증 gate와 새 CARLA 합격은 미충족이다. 규칙 wrapper가 기본 요청 속도를 더 제한하는 구조이므로 기본 Risk에서 이동 요청0인 실패를 규칙 출력 재사용으로 통과시킬 수 없다.

## 실제 원인과 한계

공통 경로는 불확실 박스→전체 발행 보류→0속도다. 정상 객체는 객체별 근거를 통해 Risk에 반영되지만 미확정 객체의 안전한 해제 근거가 없다. 신원 없는 C가 생긴 뒤 검출이 비어도 새 정책은 이를 빈 통로로 간주하지 않는다. 이 보수적인 기억은 원래 실패의 liveness 해결책이 아니다.

S2 제공 audit의 지지점21~37개는 실제 잘린 보행자 부근이다. 박스 아래 변을 새 발 위치로 사용하지 않았다. 버스290은 버스 전면 경계 부근의 반복 박스와 넓은 깊이 분포다. 실제 사람의 가능성을 온라인에서 지울 근거로 쓰지 않았다. lap_kids의 다중 깊이·희소점·깊이 불일치에도 같은 한계가 있다.

S6 원본 최초 실패 tick213306은 약13×29px 박스, 지지 깊이28.4196m, 지면 광선33.8334m로 잔차5.4138m다. 근거리 도로점 z 중앙값 .004704m여서 큰 지면 높이 오차만으로 이 잔차가 설명되지 않는다. RGB는 작은 도로변 구조물 부근이고 평가 ground_truth_json은 빈 배열이다. 오검출 가능성을 뒷받침하지만 GT를 온라인 제외에 사용하지 않았다. 제공 audit와 새 S6 audit의 완료는 시나리오 합격이 아니다.

S6 같은 rules15 입력을 PR5/7da9a8a와 PR6/ed14cd6에 넣으면 둘 다 정지한다. Fusion 사유 차이는0틱, 속도 차이1틱은 s=0의 초기화 tick212723이다. 실패 구간의 정지 원인이 PR6에만 새로 생겼다는 증거는 없다. 전체 규칙·실제 차량 회귀는 미확정이며 rules13 성공과 다른 입력이라는 제한을 유지한다.

## 변경과 검증

재생기의 stamp 반올림 1초 연속 gate, Header 없는 estop/reset 인덱싱을 수정했다. 기존 출력 재사용을 막는 whitelist/hash-bound 읽기 전용 인덱스와 held/해제·객체 품질 기록을 추가했다. 다음 수집에는 Fusion/Health/rule detector 덤프·덤프 해시·규칙 모델 해시와 기존 estop/reset 입력을 보존한다. 합의서를 먼저 갱신했으며 pp_msgs/토픽 정의와 온라인 임계값은 바꾸지 않았다.

8패키지 빌드35.2초 성공. Humble/Python3.10 최종 Python558건+규칙core25 PASS, 합성ROS 보류 기본/규칙 각18, 부분 pipeline spread/truncated_rule 각16틱 PASS. 이 검사는 실제 재출발·완주 증거가 아니다. 소형 영수증은 `results/rules15_20261216/ssd_replay`다.

지연은 헤더 정렬 입력 뒤 ego 발행부터 같은 tick Risk/target 응답까지의 단일 executor wall 시간이다. C3 추론과 원래 DDS 대기를 제외하므로 연구실 전체 인지→판단 지연과 직접 비교할 수 없다. 기존 합성 정책 비용과 합산하지 않는다. 평균/p50/p95/최대/누락률은 케이스별 결과에 남긴다. 전체50ms 달성 주장은 하지 않는다.

## 연구실 재개와 quickcheck

이 노트북에는 CARLA 설치/서버와 Docker CLI가 없고 NVIDIA 드라이버 통신도 실패했다. 새 CARLA0회다. 실제 5초 이내 출발·완주·충돌·속도초과·S6 3초 정지/저속 통과는 미검증이다. 현재 실패본에 아래 주행을 실시해 통과본이라고 부르지 않는다.

원본 이동 요청 gate가 확보된 후, 연구실의 기존 `~/pp_jw_ws`, `~/carla`, `~/pp_runs/rules_summary.py`, `~/pp_runs/stuck_diag.py`, 보존 rules13 경로가 있는 환경에서 다음을 사용한다. SSD 실제 경로를 먼저 lsblk/findmnt로 확인한다.

```bash
bash /실제_SSD_마운트/tools/quickcheck.sh feat/yongjae-object-evidence-20261216
```

quickcheck는 별도 작업본 빌드→S2 끔/켬→S6→버스290을1배속 실행한다. finished/충돌0/zone_over30=[]를 확인한다. S2 횡단 완료 후5초 이내 실제 출발과 lap_kids는 별도 확인이 필요하다. 스크립트는 carla_clean.py로 모든 차량/보행자를 제거하고 마지막 서버를 강제 종료하므로 다른 실행이 없는 전용 서버에서만 쓴다. 판정 기준은 완화하지 않았다.

재생 재개는 실행 중 프로세스/부분 출력 확인부터 한다. 현재 배치는 다음 명령으로 조회한다. 기존 출력에 중복 재실행하지 않는다.

```bash
cd /home/jaey/programming-project-troy-object-replay-20261216
tail -n 20 /home/jaey/pp_notes/rules15_object_replay_20261216/matched_01.log
cat /home/jaey/pp_notes/rules15_object_replay_20261216/matched_01/batch.json
```

남은 정책 작업은 현재 객체의 위치/대응 오차, 신원 재확인 또는 센서 유효성·가림·범위를 포함한 통로 관측의 긍정적 근거를 구현·검증하는 것이다. 그 근거 없이 C를 지우거나 B 계약을 채우지 않는다. 전체 규칙 재생에는 누락된 rule 검출의 검증된 재추론 입력 또는 신규 기록도 필요하다. 21시 제공 가능한 것은 Draft 코드·실패 증거·실행 안내이며 통과본이 아니다.

## 완료한 원본 재생 수치

선언 프로필의 진단이며 실제 재출발·완주 판정이 아니다. lap_props의 종점1표본 gate는 완주 판정에 사용하지 않는다.

| case | 입력틱 | 평가틱 | 이동 요청 | 연속0 요청초 | p95 ms | 응답 누락 |
|---|---:|---:|---:|---:|---:|---:|
| s6_rule | 3535 | 2941 | 0 | 147.00 | 73.74 | 0 |
| s2_norule | 1200 | 767 | 0 | 38.30 | 73.96 | 0 |
| s2_rule | 1200 | 556 | 0 | 27.75 | 79.41 | 0 |
| lap290_a | 4000 | 2893 | 0 | 144.60 | 73.30 | 0 |
| lap290_b | 4000 | 2893 | 0 | 144.60 | 75.88 | 0 |
| lap_kids | 4000 | 3279 | 0 | 163.90 | 66.66 | 0 |
| lap_props | 1904 | 1 | 1 | 0.00 | 0.00 | 0 |

필수 실패6종은 모두 이동요청0, 응답누락0이다. 원본 바이트의 재생 전후 SHA 일치가 각 완료 summary에 있다. rules13 S6는 SSD errno5로 노드 실행0회다. lap_props PR6는 최종 해시 확인 실패이므로 완료로 표시하지 않는다.
S6 새 정책은 기존 PR6보다 emergency 요청251틱이 추가된다(첫 차이213384의 ego속도는 매우 작은 양수). 보호 제거는 없지만 추가 제동의 실제 영향은 미검증이며 정상 동작 회귀 통과로 부르지 않는다.
소형 기계 판독 결과는 [original_results.json](../results/rules15_20261216/ssd_replay/original_results.json). 대형 JSONL/CSV·출처 계획·명령·로그는 위 Linux 결과 경로에 보존했다. pp_share 업로드 보류는 유지한다.

SSD 읽기 복구 뒤 정확한 재개 예시(같은 출력 경로 재사용 금지):

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export PYTHONDONTWRITEBYTECODE=1 ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=123
/usr/bin/python3 -B scripts/run_uncertainty_originals.py \
  --archive /media/jaey/PP_BAGS/rules13_pr5b_20261216 --only s6_rule \
  --baseline-source /home/jaey/programming-project-troy-pr6-replay-base-20261216 \
  --pr5-source /home/jaey/programming-project-troy-pr5-replay-base-20261216 \
  --output /home/jaey/pp_notes/rules15_object_replay_20261216/rules13_s6_matched_04
/usr/bin/python3 -B scripts/run_uncertainty_originals.py \
  --archive /media/jaey/PP_BAGS/rules15_pr6_20261216 --only lap_props \
  --baseline-source /home/jaey/programming-project-troy-pr6-replay-base-20261216 \
  --output /home/jaey/pp_notes/rules15_object_replay_20261216/props_retry_02
```

위 SSD 경로는 이번 실제 관측 경로이며 재연결 뒤 같다고 가정하지 않는다. lsblk/findmnt 확인 후 실제 경로를 대입한다. 기존 01/02/03 실패 산출물은 보존한다.
