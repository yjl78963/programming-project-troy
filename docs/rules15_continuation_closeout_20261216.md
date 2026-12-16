# PR8 최종 재개 결과 — 2026-12-16

**장기 정지 전체 해결 실패, Draft 유지.** 정책 코드 `13166a51219f39c366e2eed34b10a418980e2c1a`, 브랜치 `feat/yongjae-object-evidence-20261216`. 최종 소스8종 재생·비교·동일조건 비용 측정을 완료했으며 원본 조건 gate와 새 CARLA 합격은 확보하지 못했다. 결과 커밋은 PR8 HEAD를 따른다.

## 확인한 원인과 실제 수정

S2는 정상 발 측정 이후 박스가 잘려 발 투영을 못 하지만 같은 사람의 현재 독점 LiDAR 몸통 지지는 남았다. 이를 직전 신뢰 ID·측정 연속성·현재 박스 투영·지면 반환과 연결해 조건부 측정으로 유지하고, 위치 모델 여유와 반대편 현재 궤적/진입 보호를 적용해 최대0.5m/s 요청을 만든다. 원래 발 stamp를 현재 측정으로 갱신하거나 잘린 박스 끝을 발로 쓰지 않는다.

버스290·S6·lap_kids는 신뢰 위치/ID 없이 시작한 미확정 검출의 기억이 남는다. 현재 관측이 비어도 재식별되지 않은 C 위험을 지울 긍정적 근거가 없다. S6 오검출은 의심되지만 깊이 혼입·발 모델/보정 불확실성과 구분이 덜 됐으며, 서로 다른 rules13/15 입력의 성공 차이만으로 코드 회귀를 확정하지 않는다.

13166a5는 새 연속성 JSON이 없는 **유효한 명시적 legacy WITHHELD**에서도 기존0속도 Risk 응답을 유지한다. 6c 버전의 lap_kids8틱 json.loads(None) 회귀를 고쳤고, 동일 tick/stamp8개 전부 Risk1개·목표0·READY로 복구했다. 정상 PUBLISHED에 근거 없음은 여전히 오류이며 품질 복원/이동 허용/위험 기억 삭제를 하지 않는다.

## 정책 상태와 적용 한계

- A: 현재 통로 위험·진입 가능성이 있으면 기존 정지/양보 유지.
- B: 검증된 metric 오차 계약이 없어 비활성. 근거 없는 계약을 채우지 않았다.
- C: 기존 신뢰 ID와 현재 지지를 연결하는 일부만 조건부 제한 이동 후보. 신뢰 ID 없는 신규 미확정 검출은 정지 유지.
- D: Health·시간/TF·입력 오류와 estop/MRM/MRC 보호 유지. Fusion stream 변경은 세션 오류로 잠그고 held 기억을 보존한다.

실험 기본 false다. body radius0.3m와 depth0.5m에서 위치 모델 여유1.1m를 사용하지만 인증된 캘리브레이션 오차 상한은 아니다. 지면0.05m gate는 반환과 선언 평면의 일관성이지 도로 오차 보증이 아니다. 현재 궤적 변동을 모든 방향의 미래 최고 속도 보증으로 부르지 않는다. 관측 소실·불확실성 증가·새 진입은 다시 제한한다. pp_msgs 변경 없음, 공동 진단 계약은 구현 전에 합의서에 기록했다.

## 최신 원본 센서 재생

원본과 해시 대응된 내부 사본의 clock/ego/RGB/CameraInfo/LiDAR/TF/C3 검출·지도를 새 Fusion/Zone/Health/Risk/Supervisor에 넣었다. 기록 C3 검출 재사용이며 C3 재추론·옛 판단 재발행·온라인 GT 없음. 모델 SHA `ef2e6fe4712e7d8cf3b3f1d1a02fc4f1e477845d972452670aecbb89aed98c41`, conf0.7, seed1, 원래 저장 배속0.1. 새 재생은 헤더 정렬·unpaced, 새 노드/독립 domain이다.

rule_detections와 같은 실행의 Fusion/Health 전체 덤프·검증된 지면 오차가 없다. ground z=0 선언 프로필이며 규칙 켬도 base Risk 범위다. torch/ultralytics가 없어 규칙 재추론0회. 모든8종의 현재 모듈 바이트 해시와 입력 전후 SHA를 대조했고 필수6종의 응답누락은 모두0이다.

| 입력 | 입력틱 | 평가틱 | 이동 요청 | 최장 연속0요청(s) | 마지막1초 이동 | 결과 |
|---|---:|---:|---:|---:|---|---|
|s2_norule|1200|767|716|0.350|true|조건부 부분 개선|
|s2_rule|1200|556|504|0.350|false|연속 기준 실패|
|lap290_a|4000|2893|0|144.600|false|장기 정지 미해결|
|lap290_b|4000|2893|0|144.600|false|장기 정지 미해결|
|s6_rule|3535|2941|0|147.000|false|장기 정지 미해결|
|lap_kids|4000|3279|0|163.900|false|장기 정지 미해결|
|rules13_s6|932|1|1|0.000|false|종점1표본·상대 비교만|
|lap_props|1904|1|1|0.000|false|종점1표본·상대 비교만|

S2 첫 요청은 두 사례 모두 정지 suffix 경계+0.400000초다. 이 경계는 횡단 종료 GT가 아니며 실제5초 이내 재출발을 증명하지 않는다. 버스 평가 suffix2893틱은 원래 진단2825틱보다 대기 일부를 더 포함한다. 사유 집계도 객체 발생 수와 단일 사유 조합 틱을 구분한다. 원본조건 offline gate=false/실주행 판정null이며 수집exit0을 합격으로 세지 않는다.

rules13 S6는 PR5/7da9a8a와 같은932틱에서 Risk/target/emergency/Fusion 차이0. 초기화 tick104741(s0) 상태 메시지 수만1틱 차이고 양쪽 목표0이다. 전체 prefix는 양쪽847 양수·85 제로·emergency1 요청이다. lap_props는 PR6/ed14cd6와1904틱 모든 비교 항목 차이0(양쪽718 양수/1186 제로). 세 비교 source의 zone_manager.yaml SHA도 동일하다. 이 좁은 상대 비교를 실제 완주/전체 규칙·S6 3초 정지 합격으로 확대하지 않는다.

## 동일 조건 지연과 정책 비용

| 기능 | 평균(ms) | p50 | p95 | 최대 | 누락률 |
|---|---:|---:|---:|---:|---:|
|끔|52.460|50.250|64.567|95.250|0|
|켬|77.418|76.250|96.732|152.404|0|

같은 S2 원본/설정/계측에서 다른 재생이 끝난 뒤 순차 실행했다(평가767틱). 차이는 기능 flag뿐이다. 둘 다50ms 미달. C3와 원래 DDS 대기를 제외한 ego 발행→같은 tick Risk/target wall 시간이며 전체 인지→판단50ms 결과가 아니다. 병렬 A/B 지연을 paired 성능 비교에 쓰지 않았다.

새 ground 지지 검사 평균19.849/p95 23.440ms, 이를 포함한 continuation candidates 평균20.164/p95 23.845ms다. 중첩 span은 합산하지 않는다. Risk 근거/품질 복원/해제 검사는 각각 훨씬 작다. 전체 점군 NumPy 변환·지면 검사 재사용이 다음 성능 개선 후보지만 이번 제출에서 변경하거나 개선 달성을 주장하지 않았다.

## SSD와 현재 실행 환경

초기 ro 마운트에서 단계별 O_DIRECT 표본과 필요한 케이스 복사를 검증했고 source stream=내부 사본=capture SHA를 확인했다. 마지막 원본 복사까지 새 USB/reset/I/O 오류가 검출되지 않았다. permanent repair나 케이블 자체 고장 확정은 아니다. 원본 파일은 rb로만 열었고 쓰기/포맷/수리하지 않았다. 23:36 재개 시 실제 마운트는 rw였으며 이 작업은 마운트를 변경하지 않았다. 초기 ro 관측을 전체 시간대 ro라고 주장하지 않는다. 이후 검증은 내부 사본만 읽는다.

현재 조회에서 GTX1650Ti가 정상 열거된다. 앞선 통신 실패를 현재 GPU 불능으로 단정하지 않는다. 그러나 home/opt에서 CARLA 실행 파일을 찾지 못했고 서버2000~2002 listener·Docker CLI도 없다. 새 CARLA0회. 실제 S2 횡단 종료+5초 출발/완주, 버스·S6 완주, 충돌0·30km/h 초과0, S6 3초 정지·저속 통과와 kids 실주행은 미검증이다.

## 검사·전달과 재개

Python593+rule core25 PASS, 최신 소스의 실제 ROS overlap 기본/규칙각16틱 zero reply 및 Fusion 재시작 기본/규칙각12틱 target0·held 유지·MRM PASS. source와 결과 버전을 섞지 않았다. 23:30 이전13166a5 코드·S2/안전 영수증을 push해 제출본을 확보했다. 최신8종 정리는 중단 뒤23:36에 이어 확정했으며 23:30까지 문서/모든 결과 게시가 끝났다고 소급하지 않는다. 21시 통과본은 없었고 현재도 Draft 검토본이다.

연구실 기존 전용 서버·작업본/모델/스크립트 준비 뒤 기준 명령은 아래와 같다. **현재 전체 gate 미충족·기본 false이므로 통과본 재시험 요청 명령으로 보내지 않는다.** quickcheck 판정은 변경하지 않았다. S2 실제 출발5초와 lap_kids는 별도 계측이 필요하다. cleanup의 전체 actor 삭제·서버 종료 영향을 확인한다.

```bash
bash /실제_SSD_마운트/tools/quickcheck.sh feat/yongjae-object-evidence-20261216
```

전체 완료된 원본 batch를 반복하지 않는다. 다음 정책 작업은 신뢰 ID 없는 C의 재식별/현재 공간 관측/캘리브레이션 근거를 확보해 버스 a 대표에서 먼저 검증하는 것이다. 위험 삭제·시간/비율·장면 회피로 통과시키지 않는다. 성능은 지면 검사 중복 비용을 별도로 줄여야 한다.

재개 첫 명령:

```bash
cd /home/jaey/programming-project-troy-object-replay-20261216
git status --short --branch
git rev-parse HEAD
cat /home/jaey/pp_notes/rules15_policy_resume_20261216/closeout_01/holdfix_summary_table.json
```

현재 남은 실행은 없다. 결과 재정리만 필요하면 아래처럼 **새 출력**을 쓴다. 기존 원본/결과를 덮어쓰지 않는다.

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
PYTHONDONTWRITEBYTECODE=1 python3 -B scripts/finalize_continuation_results.py --root /home/jaey/pp_notes/rules15_policy_resume_20261216 --output /home/jaey/pp_notes/rules15_policy_resume_20261216/closeout_NEW
```

정확한 실제 원본 재생 명령은 각 batch.json/holdfix runtime·input_plan과 scripts/run_continuation_holdfix_20261216.sh에 있다. 이 실행기는 기존 출력이 있어 그대로 재실행하면 안 된다. 대형 로그는 Linux 결과 루트, 소형8종·비교·응답8틱·비용·runtime·원본복사 출처는 results/rules15_20261216/continuation/holdfix_*.json에 보존했다. 기존 pp_share 자동 심사/공개권한 보류는 우회하지 않았다.
