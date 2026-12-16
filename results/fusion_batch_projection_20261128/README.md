# Fusion 배치 변환·투영 검증 — 2026-11-28

기준 체크포인트 `c611edc4a2dc479e865e565b41ca955c14170bdb`, 브랜치 `feat/yongjae-project-closeout-20261118`에서 저장된 P09 다음 작업을 재개했다. Gmail/GitHub/Drive 전체 재조회는 생략했다. 직전 점검 기준 원격 trial `d3037b5`, control `ef5a29c`, 최신 팀 요청 작성자 `kkjjww62`는 그대로 참고하며 이번 실행에서 새 조회로 기록하지 않는다. 게시 범위는 로컬 커밋뿐이다.

## 변경

`fusion_distance_core.py`는 builtin float 점군·기하 파라미터를 배치로 변환한다. XYZ는 C iterator와 `np.fromiter`로 읽고, Python 좌표별 generator 호출을 줄인다. NumPy의 dot/matmul 또는 norm을 쓰지 않고 scalar와 동일한 곱셈·덧셈 순서 및 `math.hypot`을 유지한다. 검증된 높이·거리·광학 깊이·화상·박스 합집합 조건 뒤에만 원본 XYZ 중복을 제거하며, 처음 나온 점의 순서와 signed zero를 남긴다. 소유 박스·중첩 박스·지지점·클러스터·대표점 판정은 기존 코드를 사용한다.

메타데이터와 레이아웃 검사는 그대로다. 비-float 숫자, 사용자 Transform 하위 클래스, NumPy 미설치, Python 3.12 이후(sum 변경)는 기존 scalar 경로를 사용한다. `package.xml`에 `python3-numpy`를 선언했다. 빈 검출의 float 확인도 동일한 type identity 조건을 C iterator로 수행한다. partial/hold/timeout 정책은 변경하지 않았다.

## 검증

- `pp_tracking` 빌드, 단위 **98건**(신규 배치 검사5건), checkpoint 동등성 **1,000장면** 통과. 신규 검사에는 별도 임의 회전1,000장면의 투영 float 비트/최종 결과 비교, signed zero·중복·nextafter 경계·오버플로·숫자/Transform fallback·부분/중첩 박스·잘못된 입력 비교가 포함된다.
- Fusion ROS **15건**, Fusion→AEB→Supervisor 등 통합 회복 ROS **14건** 통과. clock/TF/누락/계산 deadline/빈 목록/불확실 객체 hold·복구를 포함한다.
- 원본 AEB **627틱**의 clock/TF/RGB/CameraInfo/LiDAR/검출/zone_info를 자기 실행 입력으로 재생했다. 입력 MCAP 해시는 기준과 같고, 선언한 판단 Python 소스 변경은 `fusion_distance_core.py` 하나다. 검증된 import와47개 판단 소스 해시를 `summary.json`에 저장했다.
- 시간3필드를 제외한 **39개 CSV 필드가627행 모두 기준과 일치**했다. 전체 ROS CDR 바이트 또는 모든 Object 속성의 비교는 아니다.
- TTC4410→4838 **429틱 응답 누락·중복0**, 속도0·emergency 유지. 정지4421부터 **418틱 hold**. 실제 빈 objects334틱/미발행92틱 구분과 hold 의미를 유지했다. 실제 안전 TTC 해제 이벤트는 없으며 해제 자체는 ROS 합성 검사 범위다. 독립 CSV 검사도429/418틱을 확인했다.

## Fusion 활성 콜백 시간

기준은11/27 빈 검출 최적화의 저장된 profile이다. 같은 호스트의 순차 관측이며 부하 변동과 계측 비용을 포함한다. 한 프레임의 모든 활성 drain 호출을 합산한다. DDS/입력 대기·검출·Risk·AEB·제어·CARLA는 포함하지 않는다. 전체 파이프라인20Hz 또는 WCET 보장이 아니다.

| 입력 | 평균 ms 전→후 | p95 ms 전→후 | 최대 ms 전→후 | 50ms 초과 전→후 |
|---|---:|---:|---:|---:|
| 빈 검출539틱 | 16.984→12.460 | 25.681→16.680 | 44.005→31.069 | 0→0 |
| 검출 있음88틱 | 235.444→30.892 | 255.124→41.577 | 262.104→43.488 | 88→0 |
| 전체627틱 | 47.645→15.047 | 237.617→37.748 | 262.104→43.488 | 88→0 |

wall/thread CPU의 원값은 `profile.json`과 `comparison.json`에 있다. 중첩된 stage 시간은 더하지 않는다. 초기 두 구현은 출력 비교는 통과했지만 전체 p95 62.904/51.730ms,50ms 초과60/36틱으로 목표를 넘었다. 각각 전체 점군 중복 제거와 중첩 tuple→array 변환을 줄인 뒤 최종 수치를 얻었다. 그 source hash와 통계는 `exploratory.json`에 보존한다.

## 입력과 재현

[Drive 원본](https://drive.google.com/file/d/1zuvG8QgxaULVG-SWOR3BlE1xH0YKXv2M/view): `pp_share/pp_runs/integ/share_20261111_replay.tar`, MD5 `47730a55e82442014969fc0f066a8e69`, archive SHA-256 `1f0d2318c6ab363b073376b1560927f90641aa16e7273bd1501052690bdb7d63`. 로컬 bag `/home/jaey/pp_notes/aeb_replay_20261127/raw/closed_s2_d14_aeb_replay_det`는 원본 그대로 읽었다. 기록된 객체/AEB 진단/제어 출력은 노드 입력으로 사용하지 않았다.

`environment.json`의 환경을 저장소 루트에서 적용하고 `commands.json`의 argv를 실행한다. 재실행 시 output 경로는 모두 아직 없는 새 경로로 바꾼다. 주요 원본 검증 명령:

```bash
/usr/bin/python3 -u scripts/profile_recorded_fusion.py \
  --bag /home/jaey/pp_notes/aeb_replay_20261127/raw/closed_s2_d14_aeb_replay_det \
  --baseline results/fusion_empty_detection_20261127 \
  --allow-source-change src/pp_tracking/pp_tracking/fusion_distance_core.py \
  --output-root /home/jaey/pp_notes/aeb_replay_20261128/batch_projection/accepted_profile
```

첫 탐색 단위 실행은 ROS 환경 미적용으로 sensor_msgs import에 실패했다. Humble/install source 후 최종98건은 모두 통과했다. 원본/빌드/install/runtime 로그/임시 index/인증 정보는 Git에 포함하지 않는다. 작은 검사 로그와 파생 CSV/JSON만 저장한다.

## 남은 작업

P09 연구실1배속 일반 Fusion의 p95≤40ms·SUPERSEDED0 및 전체 파이프라인20Hz는 미검증이다. 이 bag의 검출 있는 프레임 p95는41.577ms이며 다른 데이터/호스트로 일반화하지 않는다. P05 같은 실행의 자차·보행자 외곽 및 전체 pipeline monotonic 자료가 필요하다. P02 크리프 격자는 검토된2/3m YAML·0.5m 횡오프셋·lateral_gap·가림 없는 기준시간·CARLA가 필요하다. S1 센서 원인/S7/곡선/cleared/wire 의존도 유지한다. 실제 충돌·범퍼 여유·새 차량 궤적은 이번 재생으로 검증하지 않았다.

최종 커밋은 `git log -1 --format=%H -- results/fusion_batch_projection_20261128`로 찾는다. 푸시·PR 댓글은 수행하지 않는다.
