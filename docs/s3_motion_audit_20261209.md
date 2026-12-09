# S3 감속 및 크리프 분석

실제 CARLA 실행은 김재원 담당이다. 이용재는 기록된 S3 주행에서 접근 비상제동·감속·크리프 정지 반복·구간 통과시간을 분석하고 새 수집 결과를 같은 기준으로 평가한다.

## 현재 원본에서 확인한 결과

| 항목 | cb1 원본 | 제어 taper 원본 |
|---|---:|---:|
| 접근 38–52.6m envelope emergency | 12틱 | 13틱 |
| 크리프 52.9–61m 보간 통과시간 | 20.592초 | 10.671초 |
| 크리프 표본 평균속도 | 0.395m/s | 0.759m/s |
| 크리프 0.1m/s 이하 진입 횟수 | 25 | 0 |
| 스쿨존 10–90m 보간 통과시간 | 35.088초 | 25.001초 |

표는 서로 다른 기존 실행의 기술 통계다. 같은 조건의 독립 검증 또는 최신 A/B 미리보기·허용 오차의 실제 CARLA 결과로 해석하지 않는다.

크리프 정지 진입은 직전 |speed|>0.1에서 현재 |speed|≤0.1로 내려간 틱이다. 이 중 직전 speed≥0.5인 한 틱 급정지는 기본 52.9–61m 구간에서 cb1 18회·taper 0회다. 전체 cb1 CSV에서 같은 기준의 급정지는19회이며, 그중 tick1969는 경로 끝 s98.36m의 정지다. 기본 크리프 구간에는18회가 포함되므로 전체 횟수와 구간 횟수를 구분한다. 해당 틱 목록은 결과 JSON에 보존한다.

옛 CSV에는 개별 header stamp와 EgoState.accel이 없다. 위 시간은 명시한 0.05초/틱과 위치 사이 선형 보간으로 계산한 추정치다. 속도 차분 감속은 별도로 표시하며 실제 accel의 최대값을 대신하지 않는다. 측정 감속≤3m/s² 판정, 충돌·전면 여유·완주 이벤트·전체 처리시간·가림 없는 기준 대비 +20%는 이 CSV만으로 확정하지 않는다.

taper의 크리프 정지 반복 해소는 관측되지만 접근 emergency 13틱이 남는다. S3 마무리에는 김재원의 최신 미리보기+허용 오차+taper 실제 주행이 필요하다. 현재 크리프 속도나 반응시간을 올려 이 판정을 회피하지 않는다.

## 사용한 원본

- /home/jaey/pp_notes/closeout_20261118/share_20261111_csv.tar.gz 안 closed_s3_prop_cb1.csv.
- 같은 archive의 video_s3_nocreep_c322.csv. 가림 앞 약53.76m에서 끝난 미완료 구간이며 통과시간을 생성하지 않는다.
- Drive pp_share/pp_runs/integ/closed_s3_prop_taper.csv. ID 1oFHhEGAoyTELleUK1MkjUCaAYubJde5K, 108882바이트, 2026-11-16 12:03:56.054 UTC 수정.
- taper 원본 MD5 6ba761cfb57263d150bdae9e5552cd5f, SHA256 400c3410b343f03768cfd818168c7eea67961bfa463cf0a97509cc4855e28145. Drive 메타데이터와 로컬 바이트를 대조했다.
- 원본 taper CSV는 /home/jaey/pp_notes/s3_finish_20261209에 보관한다. 원본 archive/CSV를 저장소에 추가하지 않는다.

## 실행 명령

~~~bash
python -B scripts/analyze_s3_motion.py \
  --archive /home/jaey/pp_notes/closeout_20261118/share_20261111_csv.tar.gz \
  --member closed_s3_prop_cb1.csv --legacy-dt 0.05 \
  --label cb1 --output /새/출력/cb1

python -B scripts/analyze_s3_motion.py \
  --csv /home/jaey/pp_notes/s3_finish_20261209/closed_s3_prop_taper.csv \
  --legacy-dt 0.05 --label taper \
  --compare-before /새/출력/cb1/motion.json --output /새/출력/taper
~~~

기본 gate는 Town10 S3 요청에서 지정한 접근38–52.6m, 크리프52.9–61m, 스쿨존10–90m다. 다른 도로의 S3에 그대로 적용하지 않는다. 출력 폴더가 있으면 덮어쓰지 않는다.

## 김재원 수집 자료가 오면

이전 전달 패키지도 /planning/speed_requests를 bag에 기록하므로, 새 CARLA 실행을 추가로 시키지 않고 그 원본을 이용재 측 최신 평가기로 재처리할 수 있다.

~~~bash
source /opt/ros/humble/setup.bash
source install/setup.bash
PYTHONDONTWRITEBYTECODE=1 python -B scripts/evaluate_final_carla_capture.py \
  --capture /받은/실행폴더 --output /받은/실행폴더/review_s3

PYTHONDONTWRITEBYTECODE=1 python -B scripts/analyze_s3_motion.py \
  --capture /받은/실행폴더 --evaluation /받은/실행폴더/review_s3 \
  --label latest_s3 --output /새/출력/latest_s3
~~~

새 ticks.csv는 실제 risk SpeedRequest의 개수·speed·emergency·reason을 보존한다. 단순 PUBLISHED 진단을 emergency 사유로 바꾸어 쓰지 않는다. 중복/누락 요청은 미확인으로 남긴다. summary.json에는 ticks.csv와 events.json의 SHA256을 저장하며 분석 시 실행ID와 CSV 해시를 확인한다.

새 자료의 검토 순서는 다음과 같다.

1. 수집 manifest의 적용 파라미터·소스/모델/시나리오 해시와 실제 실행 버전을 확인.
2. 접근 envelope emergency 0, 실제 accel 기준 계획 감속≤3m/s²와 크리프 정지 반복0을 확인.
3. 실제 route_finished·충돌 센서·정지 이후 이벤트, 같은 실행의 전면 형상 여유를 확인.
4. 같은 구간의 가림 없는 실제 기준 주행을 확보해 +20%를 평가. s3_baseline이나 fixed_slow 주행으로 이 기준을 대체하지 않음.
5. S2 4.5/8/14m의 충돌·전면 여유2m와 함께 확인한 뒤 속도 격자를 진행.

## 검증

scripts/test_s3_motion.py는 12개 순수 분석 검사를 수행한다. 기존 수집기18개 회귀에서 실제 SpeedRequest CDR→CSV의 emergency·reason과 출력 해시도 확인한다. 원본/검증 로그·그래프는 results/s3_finish_20261209에 있다.
