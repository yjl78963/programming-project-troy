# PR8 측정 연속성 보완 — 2026-12-16

**최신 확정 결과:** [13166a5 최종8종·회귀 복구·지연·재개](rules15_continuation_closeout_20261216.md). 이전 단계 수치는 해당 소스 당시 결과다.

**Draft 실험이다.** S2 대표 원본에서 이전0건이던 이동 요청을 생성했다. 원래 실주행 합격·전체 원본 조건 gate·전체 규칙 연결은 별개이며 아직 통과본으로 전달하지 않는다. 최신 케이스별 수치는 `results/rules15_20261216/continuation/`와 이 문서의 최종 표를 따른다. 이전6종 실패 결과는 보존한다.

## 원인과 실제 수정

S2 마지막 정상 발 측정 tick190534 이후 박스 아래가 잘렸다. 기존 발 투영은 사용할 수 없었지만, 현재 박스 안에 독점적인 LiDAR 몸통 지지가 계속 관측됐다. 기존 정책은 그 측정을 위치 정보로 연결하지 못해 TRUNCATED_BOX를 계속 전체 보류로 만들었다. 원본 표본은 `support_samples.json`이다. 센서/ego stamp·TF·CameraInfo는 기존 어댑터 검증 경로를 통과시켰다. 같은 입력에서 Supervisor READY·응답누락0인 지속 정지이며 Supervisor 입력 손실 latch가 아니다.

현재 클러스터의 중앙값·공간 범위를 산출하고, 직전 틱까지 신뢰 측정을 이어 온 같은 ID에만 연결한다. 현재 박스 안의 직전 측정 몸통 투영, 양방향 유일 연관, 기존 이동 gate, compact·vertical support, 물체 부근 실제 지면 반환의 일관성을 모두 요구한다. 현재 몸통 측정에 마지막 정상 발-몸통 XY 오프셋을 더하며 잘린 박스 끝을 발로 쓰지 않는다. 원래 발 stamp는 갱신하지 않고 현재 지지 stamp를 별도로 기록한다. 이 경로로 새 ID를 만들거나 관측 gap을 건너뛰지 않는다. 지지가 없거나 혼합 깊이·중복 연관이면 계속 보류한다.

Risk는 같은 tick/stamp의 명시적인 새 진단과 현재 객체를 함께 받았을 때만 조건부 측정을 해석한다. 위치 오차 모델 여유를 경로 쪽으로 적용한 뒤 기존 보행자·장애물·규칙·Health 보호를 계산하고, 이동 요청은 최대0.5m/s로 제한한다. wire confidence/num_points는0으로 보내서 새 근거를 모르는 소비자가 정상 측정으로 오해하지 않게 한다. pp_msgs/기존 토픽 정의 변경 없이 합의서에 진단 계약을 먼저 추가했다. AEB 코드는 변경하지 않았으며 이 재생의 proposed Supervisor는 zone/risk 요청을 사용한다. AEB 별도 모드 전체 연결은 새로 검증한 범위가 아니다.

초기 수정 s2_trial_01은 현재 위치를 연결해도 이동0이었다. 단일 틱 미분 속도의 부호 흔들림 때문에 기존1초 해제 streak가 반복 초기화됐다. 보완은 같은 ID의 현재 지지 궤적이 불확실성을 포함한 통로의 반대편에 연속 관측되고, 공간 변동 범위와 기존 예측 horizon에서 분리되며, 현재 접근·진입 위험이 없을 때만 긍정적 해제 근거로 쓴다. 다른 held ID·현재 진입·관측 손실·ID/route 불연속은 이를 무효화한다. 시간 경과/정상 비율만으로 C를 삭제하지 않는다.

## 근거 범위와 제한

- `lidar_continuation_enabled`는 Fusion/Risk 모두 기본 false다. 평가 runtime에서만 명시적으로 true를 사용했다. 검증된 metric B 계약을 임의로 채우거나 활성화하지 않았다.
- 몸통 반경0.3m는 기존 pedestrian_radius, depth0.5m는 기존 위치 정책에서 가져왔다. 여유1.1m는 두 몸통 반경+깊이 모델 오차다. 이 값은 실제 캘리브레이션 오차의 인증된 상한이 아니다. 지면0.05m는 현재 반환과 선언 평면의 일관성 gate이며, 지지점이 있다는 이유만으로 실제 노면 오차를 증명하지 않는다. 지면10점·수직 span0.3m·XY spread0.25m도 조건부 관측 gate다. threshold는 기존 ROS/YAML 설정 체계에 둔다.
- 원본 Fusion/Health 덤프·ground/feet 공급자의 검증된 오차 계약이 없다. ground z=0 및 소스 기본값을 선언한 별도 조건이다. 새 근거가 있어도 검증된 모든 방향 reachable-ball B 증명으로 부르지 않는다. 반대편 현재 궤적의 낮은 변동으로 미래 최고 속도를 보증하지 않으며 기존 현재 접근/예측 보호를 유지한다. 따라서 실험 기본 비활성·Draft 유지가 필요하다.
- A는 위험 정지 유지, B는 기존 검증 계약 없이는 비활성, C 중 현재 측정으로 같은 ID를 다시 연결할 수 있는 일부만 조건부 제한 이동 후보, 연결 근거 없는 C는 정지다. D는 입력/시간/TF/센서 손실의 기존 보호다. LiDAR 무반환·방위각 하나·버스 검출·GT는 해제 근거가 아니다.
- 원본 기록 C3 검출(conf0.7)을 재사용했다. RGB/CameraInfo/LiDAR/TF/clock/ego를 실제 수정 Fusion/Zone/Health/Risk/Supervisor에 넣었다. 옛 객체/Risk/target/control/GT는 온라인 입력으로 사용하지 않는다. C3/rule 재추론은 실행하지 않았다. rule_detections가 없으므로 켬 사례는 base Risk 진단이다.
- 평가 경계는 녹화 ego의 마지막 정지 suffix다. 횡단 종료 GT 시점이 아니다. 고정 ego 재생의 요청 시점을 실제5초 재출발·충돌0·완주로 보고하지 않는다.

## SSD 보존과 실행

사용자 포트 변경 완료 응답 뒤 O_DIRECT 시작/중간/끝4KiB·4MiB·64MiB 표본과 S2 off 전체3,915,382,404바이트를 읽었다. source stream·내부 사본 rehash·capture SHA가 일치하고 그 시간대 새 USB/reset/I/O 오류는 없었다. 재연결 뒤 논리 USB 경로는 기존 usb2-2/device10이라 다른 포트 재인식을 로그로 확정하지 않는다. 샘플·해당 복사 성공을 SSD 전체 안정성 보증으로 확대하지 않는다. 원본은 PP_BAGS UUID FF2B-E485의 실제 ro 마운트에서 읽었고 수정·포맷·수리하지 않았다.

후속 실행기는 케이스별로 필요한 원본만 내부 SSD에 복사하고64MiB마다 새 커널 오류를 감시한다. 원본 stream hash=사본 hash=capture hash를 요구한다. 오류가 재발하면 대형 읽기를 중단한다. 결과 경로가 이미 있으면 덮어쓰지 않는다. expanded_01은 journal 날짜 파싱 오류로64MiB 뒤 중단했고 원본 오류/재생 성공으로 세지 않는다. expanded_02가 수정 실행이다.

```bash
cd /home/jaey/programming-project-troy-object-replay-20261216
source /opt/ros/humble/setup.bash
source install/setup.bash
export PYTHONDONTWRITEBYTECODE=1 ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=124
# 먼저 기존 실행·batch.json 확인. 동시 중복 실행 금지.
ps -eo user,pid,etime,args | rg '[r]un_continuation|[r]eplay_uncertain'
cat /home/jaey/pp_notes/rules15_policy_resume_20261216/expanded_02/batch.json
# 미완료 케이스만 지정하고 출력 번호를 새로 부여한다.
python3 -B scripts/run_continuation_originals.py \
  --archive /media/jaey/PP_BAGS/rules15_pr6_20261216 \
  --only s2_rule lap290_a lap290_b s6_rule lap_kids \
  --output /home/jaey/pp_notes/rules15_policy_resume_20261216/expanded_NEW
```

정확한 각 실행 명령·원본 해시·source_sha256는 케이스 `input_plan.json`, runtime.json, batch.json과 copy_provenance.json에 남긴다. source HEAD가 bb59e78이어도 실제 미커밋 수정은 source_sha256로 식별한다. 제출 커밋에서 그 해시를 대조한다. 재생은 독립 ROS domain/새 노드·새 출력으로 실행한다. exit2는 선언 프로필 또는 이동 gate 미충족이며 exit0을 시나리오 합격으로 삼지 않는다.

## 연구실 실제 주행

현재 CARLA 설치/서버·Docker CLI·정상 GPU 환경을 확보하지 못해 새 CARLA0회다. S2 실제 횡단 종료+5초 이내 출발, 버스/S6 완주, 충돌0, 스쿨존30km/h초과0, S6 3초 정지·저속 통과 및 kids 완주는 미검증이다. SSD tools/quickcheck.sh의 실제 판정 기준을 바꾸지 않는다.

전용 연구실 서버의 기존 준비 조건을 확인한 뒤 실행 명령은 `bash /실제_SSD_마운트/tools/quickcheck.sh feat/yongjae-object-evidence-20261216`이다. 현재 기본 false이므로 이 명령만으로 실험 정책이 활성화되지 않는다. 실험 true 설정의 검토·전체 rule/AEB 경로 검증과 원본 조건 gate를 확보하기 전 통과본 재시험을 요청하지 않는다. quickcheck의 actor 삭제/서버 종료 영향을 사전에 확인하고 S2 출발5초와 lap_kids는 별도 계측한다. 기준을 통과시키기 위해 도구/장면/모델 conf를 바꾸지 않는다.

## e5f888e 중간 수치 (재시작 보호 보완 전)

실행 완료 뒤 소형 결과와 아래 표를 갱신한다. 실행 중·실패·미검증은 성공으로 바꾸지 않는다.


| 규칙15 새 정책 | 평가틱 | 이동 요청 | 최초 요청(정지 suffix 기준) | 마지막1초 연속 이동 | 판정 |
|---|---:|---:|---:|---|---|
| S2 끔 |767|716|0.400000005s|true|조건부 요청 개선, 원본 gate 미충족|
| S2 켬(base Risk) |556|504|0.400000006s|false|부분 개선, 연속 기준 실패|
| 버스290 a/b·S6·lap_kids |—|—|—|—|재생 진행 중|
| rules13 S6·lap_props 비교 |—|—|—|—|앞선 배치 뒤 순차 대기|

Python589건+rule core25 PASS. 기능 true ROS partial/truncated·rule/spread 각16틱 PASS, 기본 legacy 보류·rule 보류 각18틱 PASS. 새 잘림/무지지/깊이혼합/연관모호/ID 변경·소실/현재 진입/다중 위험/오래된 상태·잘못된 헤더·품질 검사 및 기존 Health/estop/MRM/MRC suite를 포함한다. 설정 pin 실패를 우회하지 않고 기존 파일을 복원한 뒤 최종 검사를 통과했다. feature true의 실제 전체 Health/estop fault 주입 주행을 대신하지 않는다.

S2 끔 지연 mean94.152/p50 91.029/p95 123.980/max167.414ms, 누락0. 이전 동일 계측 기준 시험은 결과에 보존하나 CPU 부하를 통제한 동시 paired 성능 실험은 아니다. C3 추론·원래 DDS 대기를 제외한 헤더 정렬 후 ego→Risk/target wall 시간이며, 전체 인지→판단50ms 달성 아님.


규칙 검출 재계산 가능성도 확인했다. SSD rule_v1.pt와 원본 RGB는 있지만 현재 ROS Python3.10에 torch/ultralytics가 없고 정상 GPU도 없으며, 원본 rule detector runtime 덤프가 누락돼 같은 설정임을 복원할 근거가 부족하다. 의존성을 설치했다고 원래 조건이 검증되는 것은 아니다. 이번에는 규칙 재추론0회로 유지하고 base Risk의 결과를 전체 rule 검증으로 바꾸지 않는다. 후속은 기존 연구실 추론 환경에서 동일 모델 해시·확인된 conf/해상도/반정밀도·runtime을 기록한 별도 조건 재추론 또는 새 원본 수집이 필요하다.


## 22:00 재시작 보호 보완

追加 검토에서 동일 numeric ID가 Fusion 재시작 후 재사용될 경우 새 연속성 근거가 이전 프로세스와 연결될 수 있는 빈틈을 확인했다. opted-in Risk는 같은 상태의 검증된 object_evidence_v1 stream_id에 세션을 묶도록 보완했다. 프로세스가 바뀌면 held 기억을 지우지 않고 해당 실험 세션을 재초기화하기 전까지 입력 오류 보호를 유지한다. 잘못된 최초 상태는 세션을 바인딩하지 않는다. 이 변경으로 영향을 받는 원본 시험은 최종 노드로 S2 대표부터 다시 실행한다.

expanded_02는 S2 켬·버스 a/b만 완료했고 S6를22:00에 SIGINT로 중단했다. lap_kids와 대기 중이던 비교·전체 지연 계측도 아직 미실행이었다. 이전 표를 새 수정본 검증으로 대신하지 않는다. 부분 산출물과 cancelled_2200.json을 보존하고 SHA 대조한 내부 사본/읽기 전용 인덱스만 재사용한다.


재시작 보호 최종 소스의 S2 끔은 stream_s2_02에서 다시1200틱 실행했다. 평가767틱 중716 이동, 최초+.400000005s, 마지막1초 연속 이동true, 누락0, 원본 불변을 재확인했다. 검사도 Python591+rule25 및 ROS 기능 true 각16·legacy 기본/규칙 각18로 다시 통과했다. 이전e5 영수증과 구분해 *_stream.json 및 s2_stream_receipts.json에 저장했다. 나머지는 remaining_final_01에서 검증 중이며 아직 통과 결과가 아니다.


추가 실제 ROS 재시작 시험은 일반 부분보류16틱 뒤 Fusion을 파괴하고 같은 이름/숫자 ID를 새 프로세스 상태로 생성했다. 기존 held 기억을 유지하고 재시작12틱 모두 target0, Risk stream_fault true 및 기존 binding 유지, Supervisor MRM/latched를 확인했다. restart_ros_02.json이 완료 영수증이다. 첫01은 검사 기록부의 mode 문자열 처리 오류로 완료하지 못했으며 성공으로 세지 않는다. 온라인 노드 코드는6c09637 이후 바뀌지 않았다.


22:44 완료5종의 최종 소스 해시를 대조해 partial_final_receipts.json을 저장했다. S2 끔716/767, 켬504/556, 버스a/b각0/2893, S6 0/2941이며 아직 lap_kids·비교·paired timing은 진행/대기다. S6 미확정 현재 관측은 INSUFFICIENT_POINTS288, AMBIGUOUS_DEPTH181, LIDAR_DEPTH_DISAGREEMENT882틱이다. 버스의 정지 suffix 평가 정의는 원래 진단 구간과 달라 해당 사유 개수를 직접 등치하지 않는다. 기본뿐 아니라 규칙 wrapper 실제 Fusion 재시작12틱도 target0/held 유지/stream_fault/MRM을 통과했다. 원본 전체 규칙 재계산 합격은 아니다.


## 이전6c 소스 필수6종 (22:47 완료·kids 응답 누락 포함)

| cases | 평가틱 | 이동요청 | 마지막1초 연속 이동 | 해석 |
|---|---:|---:|---|---|
| S2 끔 |767|716|true|조건부 제한 요청 개선|
| S2 켬(base Risk) |556|504|false|부분 개선·연속 기준 실패|
| 버스290 a |2893|0|false|장기 정지 미해결|
| 버스290 b |2893|0|false|장기 정지 미해결|
| S6(base Risk) |2941|0|false|장기 정지 미해결|
| lap_kids |3279|0|false|장기 정지 미해결|

required_final_receipts.json에6c 모듈 해시 일치·입력 전후 SHA 불변을 대조했다. 앞5종 누락0이지만 kids는8틱 누락이 있다. runtime_*.json은 실제 사용한 선언 프로필이다. 모든 원본조건 gate=false/실주행 판정null을 유지한다. 최종 정책은 현재 관측을 연결할 신뢰 ID가 있는 S2 일부에만 효과가 있으며, 신규 미확정 객체의 긍정적 위치/재식별 근거가 없는 버스/S6/kids를 해결하지 못했다. 서행 후 관측이 끊기면 이 정책은 다시 정지할 수 있으며 고정ego 시험으로 그 실제 거동을 검증하지 못했다.


## 22:53 발견한 실제 회귀와 보완

6c의 lap_kids 평가3279틱 중8틱은 OVERLAPPING_BOXES로 Fusion이 JSON 없이 명시적 보류를 내고, 새 Risk가 json.loads(None)를 기다리다 응답을 잃었다. 최대811.9ms는 그 대기/감독 timeout을 포함한다. 이8틱에서 Supervisor는 입력누락 grace/회복 상태였으므로 모든6종 READY·누락0이라고 보고하지 않는다. 사용자 진단의 단일 객체 이유1261/459와 객체별 누적 issue2485/1137은 집계 정의가 다르다. 전자는 해당 단일 이슈 조합 틱, 후자는 다중 객체의 사유 발생 수다.

명시적 legacy WITHHELD가 same-header/fresh 상태지만 새 JSON이 없는 경우에는 기존0속도 응답만 유지하도록 고쳤다. 품질 복원·이동 허용·기억 삭제가 없고 정상 PUBLISHED에 JSON 없음은 여전히 입력 오류다. Python593+rule25 및 ROS overlap 기본/규칙 각16틱 통과 후 최신 원본 검증을 다시 실행한다. 이전6c 결과를 최종 수정본의 검증으로 대신하지 않는다.


22:58 보류 응답 수정 소스의 S2도1200틱 새재생에서716/767 이동·마지막1초true·누락0을 유지했다. Python593+rule25, 실제 ROS overlap 기본/규칙각16틱과 재시작 기본/규칙각12틱 보호를 통과했다. 최신 결과는 holdfix_* 영수증으로 분리한다. 병렬 내부사본 두묶음은 원본 검증 throughput을 위한 것이고, 비용 비교는 모두 끝난 뒤 동일 조건 off/on을 순차 실행한다.
