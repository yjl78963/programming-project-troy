# LiDAR ZoneInfo 마감과 AEB 정지 후 응답 — 11/11 실제 bag 재생

**수정 후 새 S3·AEB와 이전 두 bag 회귀 검사 모두 통과했다.** LiDAR → AEB 순서로 수정했고, 입력은 각 bag 자신의 실제 센서·clock·TF를 사용했다. 아래 값은 새 ROS 노드 출력이다. CARLA의 risk 누락·크리프 진행·supervisor latch·접촉 여부는 김재원의 같은 커밋 재시험으로 남긴다.

| bag | 검사 구간 | 새 출력 측정 | 판정 |
| --- | --- | --- | --- |
| `share_20261111_fe5.tar/closed_s3_prop_fe5_det` | 3601–4518, 918틱 | ZoneInfo 918개, 누락 0·중복 0. 계산 최대/p95 **31.957646/13.681401 ms**, 50 ms 초과 0. 발행 지연 최대/p95 **27.222104/15.949076 ms**, 초과 0 | 통과 |
| 같은 S3 후보 | 확정 3748–4518, ego s=32.567108–53.070489 m | ID 9, s_start=52·s_end=58 m, gap=**0.4915763857210178 m** 유지. 확정 후보 재사용 2틱(4073·4121), `cleared=false` | 관측 범위 통과 |
| `share_20261111_fe5.tar/closed_s2_d14_aeb_fe5_det` | 전체 7930–8556, 첫 TTC 8129→종료 8556의 428틱 | AEB 응답 누락 0·중복 0, active hold의 속도 0·emergency 유지. 정지 8140→8556의 417틱 `AEB_STOPPED_HOLD` | 통과 |
| 이전 `share_20261111_replay.tar/closed_s3_prop_replay_det` | 전체 850–1679, 830틱; 측면 통과 1100–1505, 406틱 | ZoneInfo 830개, 누락·중복 0. 계산 최대/p95 **33.845315/11.603697 ms**, 초과 0. gap=0.4915763855911801 m, 간격 0·후보 누락 0 | 통과 |
| 이전 `closed_s2_d14_aeb_replay_det` | 전체 4212–4838 입력; 첫 TTC 4410→4424의 15틱 | 빈 objects 0, 미발행 12, AEB 응답 누락 0. 문제였던 4421–4424의 4틱 모두 속도 0 응답 | 통과 |

새 S3는 원래 CARLA 실행이 ego s≈53.07 m에서 끝났으므로 **새 bag으로 61 m까지의 통과를 검증할 수 없다**. 대신 이전 S3 bag의 s=52.714061–60.974960 m 구간을 최종 LiDAR 코드로 재검사했고, ID 9·52–58 m·간격을 유지했다. ego s=61.006519 m 이후 정상 만료도 확인했다. 새 S3의 최대 ego s는 53.070869 m이며 마지막 틱의 미세 반동 때문에 마지막 행과 최대값이 약간 다르다.

## 수정 전 증상과 수정 내용

[원래 S3 진단 CSV](recorded_inputs/closed_s3_prop_fe5_det.csv)에서 risk `NO_REQUEST:WAIT_ZONE_OR_HEALTH` 235틱 + `NO_REQUEST:DEADLINE` 37틱 = **272틱**, ego s=52.549833–53.070869 m를 확인했다. 이는 기록된 과거 출력이고 새 노드 출력과 구분한다. 원래 ZoneInfo 자체는 918개였지만 risk 마감에 맞았다는 뜻은 아니다.

`fe5c7f7` 소스의 [수정 전 ROS 재생](baseline_s3/summary.json)은 3924틱(s=52.608705 m)에 `ValueError:REPLY_DEADLINE`, ZoneInfo 0개, 관측 대기 833.702107 ms를 기록했다. 전체 918입력 중 917개 발행이었다. 이 탐색 재생은 동시 작업을 포함하므로 통제된 성능 비교 실험으로 취급하지 않는다. 원래 CARLA의 272틱과 재생의 1틱을 동일한 숫자로 해석하지 않는다.

LiDAR의 동기 점군 계산을 ROS 콜백에서 분리해 단일 worker에서 실행한다. ego 수신 후 기본 **25 ms**까지 계산이 끝나지 않으면 직전 **확정 후보**로 현재 tick/header의 ZoneInfo를 먼저 발행한다. 재사용 후보는 `cleared=false`다. 확정 후보가 없으면 후보를 만들지 않고 **speed_limit=0의 알려진 정지 ZoneInfo와 zone 정지 요청**을 발행한다. 초기 3601–3604가 이 상태다. 이는 가림이 없다는 허가로 사용하지 않는다.

한 틱의 ZoneInfo는 한 번만 발행한다. 늦게 끝난 계산과 마감 후 도착한 센서는 다음 후보 상태 갱신에 사용하고 이전 틱을 다시 발행하지 않는다. route/session 변경은 generation으로 구분해 이전 worker 결과를 폐기한다. 늦게 나온 빈 결과로 새 틱의 확정 후보를 지우지 않는다. 작업은 한 개만 진행하며 대기 작업을 무한히 쌓지 않는다.

점군은 검증한 NumPy strided XYZ 변환으로 읽는다. endian·FLOAT64·행 padding도 검사했다. `base_link` 자차 마스크 **−2.6≤x≤2.6 AND |y|≤1.2**, 전방 **0–60 m**의 거친 필터 뒤, 기존 route 기준 전방 0–60 m·도로 가장자리 띠·높이 0.3–2.5 m 필터를 적용한다. **0.5 m 격자**에서 실제 XYZ 극값을 남겨 간격과 높이를 보존한 뒤 클러스터링한다. 차량 높이 지지점 및 낮은 점의 제한된 연결 조건은 유지한다. 경로 투영의 반복 BLAS 호출과 불필요한 배열 연산도 제거했다. `fusion_ros_adapter`의 기존 tuple 변환은 같은 검증·값을 유지한다.

진단에는 `processing_ms`, `publish_latency_ms`, `zone_source=CURRENT_CALCULATION/PREVIOUS_CONFIRMED/UNKNOWN_STOP`, `reused_confirmed`, 원래 후보 tick과 `unknown_stop`을 기록한다. 늦은 계산 완료 진단이 같은 틱에 추가될 수 있으나 **ZoneInfo 발행은 한 번**이며 CSV의 `zone_info_messages`는 실제 구독 수로 검사한다.

첫 탐색 수정은 계산 최대 74.935438 ms·초과 8틱이었다. 경로 투영 개선 뒤 한 재측정에서도 최대 50.884734 ms·초과 1틱이 있어, 전방 사전 필터와 격자 인덱싱을 더 줄였다. 실패 요약과 초과 틱은 [exploratory/](exploratory/)에 보존한다. 최종 소스의 위 두 S3 검사는 초과 0이다.

## AEB 시작·정지·유지·해제

| 사건 | 새 bag 틱 | ROS stamp(ns) | 실제 값 |
| --- | --- | --- | --- |
| 첫 미확정 객체 정지 요청 | 8126 | 101189848910 | v=8.0115930155 m/s, `AEB_UNCONFIRMED_OBJECT_STOP` |
| 첫 TTC 제동 | 8129 | 101339848912 | v=7.7039495801 m/s, TTC=0.3435823335 s |
| 측정 정지 | 8140 | 101889848920 | v=−0.0023461825 m/s, ego s=55.9510362206 m |
| 검사 끝 | 8556 | CSV 참조 | hold 유지, 응답 누락 0 |

기존 원본의 8140–8149는 `STOPPED`로 hold가 풀린 뒤 `request_ready=False`였고, 8140의 Fusion은 `AMBIGUOUS_DEPTH` 발행 보류였다. 새 코드는 TTC 제동 뒤 정지에 도달하면 **정지 hold를 유지**하고, 객체 보류/누락 또는 실제 빈 목록에서도 매 틱 속도 0 응답을 낸다. 사유는 `AEB_STOPPED_HOLD:<raw reason>`이다. TTC 제동 이력이 없는 초기 정지를 임의의 TTC hold로 만들지는 않는다.

정지 hold는 객체 재확인 후 **유효·완전·유한한 TTC > 기존 1.5 s**가 3틱 연속이어야 해제한다. 미확인·미발행·입력 누락·빈 목록·TTC 없음/무한대·중복 틱은 안전 횟수에 넣지 않는다. 실제 bag에서는 그 조건이 성립하지 않아 **해제 이벤트가 없고 마지막 틱까지 hold**다. 해제 경로는 실제 ROS 합성 검사에서 유효 TTC 3틱으로 검증했다. 원래 속도의 절댓값을 사용해 −0.052 m/s 반동과 −0.15 m/s 역방향 크기를 구분하는 기존 검사는 유지했다.

새 bag 첫 TTC→정지(8129–8140)의 12틱: **빈 objects 0 / 미발행 9 / AEB 누락 0**. 첫 TTC→종료(8129–8556)의 428틱: **실제 빈 ObjectArray 333틱 / Fusion 미발행 92틱 / 비어 있지 않은 발행 3틱 / AEB 누락 0**. 두 상태가 중간에 교차하므로 단일 연속 구간으로 설명하지 않는다. 실제 빈 목록도 안전 TTC 증거가 되지 않아 응답은 계속 0이다.

CSV에서 미발행은 `objects_publish_state=미발행`, `objects_count` 공란, 표시 `해당 없음`이다. 실제 빈 메시지는 개수 0과 `빈 목록 발행`이다. AEB 응답 유무·개수, 목표 속도, raw/최종 사유, TTC, 안전 횟수, hold 전환을 별도 열로 남겼다.

## 원본·버전·실행 범위

Drive에서 요청한 **두 파일만** 다운로드했다. tar 9,307,760,640 bytes, Drive/local MD5 `85c9409eca00a6f5864940bdd63196cb`; 로그 92,684 bytes, MD5 `62516faad8005def4dfcd33b2da6683d`. [다운로드·SHA-256](downloads.json), [archive 목록](archive_inventory.json), [추출 파일 해시](extracted_sha256.json). 다운로드 전 여유 공간 약 38 GiB를 확인했고 원본은 `/workspace/drive_data/pp_runs/integ/`에 보존한다. tar·MCAP·인증 설정은 Git에서 제외한다.

- 녹화 조건은 [팀원 요청](https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6791751467)의 control `c322bd0`, trial `fe5c7f7`, `p0_trial:=true response_grace:=true integration_recovery:=true`, 0.1배속 락스텝이다. S3 bag 시작은 **2026-11-11 16:35:20.848857 KST**, 594.080052 s; AEB는 **16:45:32.537894 KST**, 352.755710032 s다.
- tar에는 독립 버전 manifest와 AEB 런치 로그가 없다. 제공된 S3 런치·CSV·종합 로그와 팀원 보고를 근거로 하며, 녹화 당시 모든 소스의 전체 SHA를 archive만으로 독립 확인했다고 주장하지 않는다. [실제 토픽·수·정적 TF·CameraInfo·원본 진단](recorded_inputs/bag_topics_and_original_status.json).
- 수정 기준 parent는 `ad66ec8cc9a3e9d678b7eb774f8e0d04e468f698`이다. 각 결과에는 실제 소스 해시·import 경로·원본 MCAP 해시가 있고 [최종 소스 대조](source_manifest.json)는 **실제로 import한 모든 판단 모듈이 최종 코드와 같음**을 확인한다. 순서대로 수정했으므로 초기 재생의 미사용 모듈 전체 해시는 다른 단계일 수 있다. 결과 커밋은 이 경로의 Git 이력 및 PR #3 코멘트로 연결한다.
- 새 S3는 자체 clock 919개, ego/TF/LiDAR 각각 918개와 자체 route/zones/static TF를 사용했다. AEB는 자기 RGB·CameraInfo·detections·LiDAR·TF·ego·clock, 기록된 `/planning/zone_info`의 구역·제한속도 문맥을 사용했다. 기록된 objects·AEB 요청/진단·control 출력은 새 판단 입력으로 사용하지 않았다. 다른 실행의 문맥이나 가짜 RGB·파생 clock은 없다.
- 재생은 입력 헤더로 동기화하고 센서·TF 준비 후 ego를 전달한다. 노드 내부 25 ms 마감은 실제 적용하지만 **원래 DDS 수신 순서/지연과 0.1배속 CARLA 실행 전체를 재현하지 않는다**. 계산 시간은 worker 경과 시간, 발행 지연은 ego 콜백 접수→publish 시간이다. 상류 센서 전송·GPU 검출 및 risk 구독자 수신 지연은 포함하지 않는다. 기록된 ego 움직임은 고정이다.

스쿨존 기록 속도에서 30.0 km/h 초과는 새 S3 830틱·새 AEB 539틱·이전 S3 686틱·이전 AEB 540틱 모두 **0**이다. 최대값은 [요약 JSON](summary.json)에 있다. 이는 입력으로 기록된 속도에 대한 값이다.

## 결과·검사 파일

- 새 [S3 918틱 CSV](s3/ticks.csv) · [자동 요약](s3/summary.json), 새 [AEB 627틱 CSV](aeb/ticks.csv) · [중요 구간](aeb/critical_ticks.csv) · [자동 요약](aeb/summary.json).
- 이전 [S3 830틱 CSV](old_s3/ticks.csv) · [자동 요약](old_s3/summary.json), 이전 [AEB CSV](old_aeb/ticks.csv) · [4410–4424 CSV](old_aeb/critical_ticks.csv) · [자동 요약](old_aeb/summary.json).
- [전체 JSON 요약](summary.json), [실제 실행 명령·폴더](commands.json), [Ubuntu 22.04 명령](../../docs/zone_deadline_stopped_hold_20261111.md), [빌드·회귀 로그](checks/).

8패키지 빌드 성공. LiDAR 코어 30개, AEB hold 17개, 자차 마스크 6개, 부분 위치 16개, 판정기 12개 통과. ROS 검사는 마감/늦은 결과/시작/되감기/늦은 센서 6개, 제동·자차점 10개, 가림 통합 16개, 기존 recovery 14개 통과했다. 과거 검사 중 “입력 없으면 ZoneInfo 없음” 가정은 새 계약에 맞춰 **후보 없는 속도 0 ZoneInfo**를 확인하도록 바꿨고, 테스트에서 센서를 50 ms 뒤에 보내던 helper도 명시적인 정상 순서로 수정했다. 별도로 실제 늦은 입력의 다음 상태 갱신·중복 방지도 검사한다.

기존 결과 **99개 파일**은 ad66ec8과 바이트 단위로 같다([보존 검사](preserved_results.json)). **11/10 AEB audit 273054–273070은 같은 실행의 LiDAR·정적 TF 미녹화로 판정 불가 유지**다.

김재원 후속: 동일 최종 커밋으로 0.1배속 락스텝의 risk 응답 누락, S3 크리프 진행, 정지 후 supervisor latch·접촉, S3/S2 proposed·LiDAR 4.5·14 m/기준 A 4.5·8·14 m/R1·R2를 재시험한다. 실제 재시험과 기준 A 14 m 새 녹화 결과를 받은 뒤 발표 반영을 판단한다.
