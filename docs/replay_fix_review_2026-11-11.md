# 11/11 수정 검토 초안 — 실제 bag 재생 대기, push 보류

> **과거 인수인계 스냅샷:** 아래의 “원본 bag 없음/실제 재생 0건”은 이전 환경의 상태다. 현재 환경에서 실행한 결과와 수정 버전은 [11/12 후속 검증](recorded_replay_20261112.md) 및 [실제 bag 결과](../results/recorded_replay_20261112/README.md)를 따른다. 이 문서는 이전 제한과 검증 이력을 보존한다.

대상: [CARLA 결과 코멘트 6771504340](https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6771504340), control `c322bd0b8e2c7f63d6dfd0a8f10bc9d1902b1c54`, 기존 trial `490797adc00d41da5b64b7ca03b48ee6fe35d556`.

**현재 상태: 로컬 수정·합성 회귀 완료, 실제 원본 bag 재생 0건. CARLA 재시험 준비 완료로 표시하지 않는다. 연구실 확인 전 GitHub 코드 push를 하지 않는다.** 수정 검토본은 채팅과 PR 코멘트의 패치로 전달한다. 이 문서의 결과는 공유 문서함 최신 파일을 읽었다는 의미가 아니다.

## 수정

1. 위치 미확인 박스를 직전 객체와 유일하게 연결하지 못하면 해당 틱의 ObjectArray 발행을 보류한다. 이유는 `UNLOCALIZED_DETECTIONS_WITHHELD`이며, 확인된 위치의 내부 추적 상태는 보존한다. 빈 목록으로 바꾸지 않는다.
2. AEB TTC 제동 후 속도<0.1m/s 또는 새로운 안전 TTC 3틱 연속까지 제동을 유지한다. 빈 목록·누락·불확실 입력·중복 틱은 안전 TTC 근거로 세지 않는다. 기존 AEB가 먼저 발행하는 정상 속도 요청도 잠시 보관한 뒤 최종 제동 판단만 한 번 발행하므로 순간적인 정상 속도 요청이 새지 않는다.
3. LiDAR→base_link 변환 뒤, map 변환과 클러스터 전 `-2.6≤x≤2.6, |y|≤1.2`인 자차 점을 제외한다. 필터 프레임과 제거 점수를 `/planning/occluder_status`에 기록한다. 유효한 자차 점만 있는 입력과 실제 센서 누락을 구분한다.

Object 메시지 형식·보호된 통합 원본·제동 계수·TTC 임계값·기존 control 코드는 변경하지 않았다. c322bd0과 이전 bf12c9e 사이의 변경은 controller.py와 tune_controller.py이며, 통합 launch/context/Fusion 제공자는 동일함을 확인했다.

## 로컬 검증의 범위

- 순수 검사: 제동 유지12, 자차 마스크6, 부분 위치 처리14.
- 실제 ROS 노드·합성 입력 검사6: 빈 목록 후 제동 유지, 안전 TTC3틱 해제, objects 누락 후 제동 유지, 미연결 박스 보류, s=52.74까지 자차 점 제거, 유효한 자차 점만 있는 구름.
- 재생 도구 자체는 합성 CDR 파일 두 개(LiDAR10틱, AEB9틱)로 입력 읽기·노드 전달·CSV 출력과 합성 표기 보호를 확인한다. 이 결과를 실제 bag 결과로 집계하지 않는다.

이번 임시 ROS 작업본에서 기존40개는 재실행 통과했다. 기본48개는 `.git` 없는 소스 복사본에서 `git rev-parse HEAD`가 실패해 검사 진입 전에 중단됐다. 이 초안의 기본48개 재검증 완료로 기록하지 않으며, Git 메타데이터가 있는 복원본에서 다시 확인해야 한다. 소스 해시와 성공·실패 로그는 인수인계 증빙에 보존한다. 실제 기록 재생이 필수이므로 이 검사들이 통과해도 CARLA 재시험용 확정본으로 전달하지 않는다.

## 실제 bag 재생 입력과 기준

| archive/실행 | 모드 | 검사 범위 |
|---|---|---|
| share_20261110_lidar.tar / S3 | lidar | 실제 bag 전체, 후보52~58m 및 gap0.2~0.5 유지 |
| share_20261111_rec.tar / S3 | lidar | 같은 기준, 자차 접근 후 gap0 발생 여부 |
| share_20261110_aeb_audit.tar / 기준 A14m | aeb | 273054~273070, 빈 objects 발행0 및 제동 유지 |
| share_20261111_rec.tar / 기준 A14m | aeb | 1008255~1008270, 같은 기준 |

현재 이 작업공간에 세 archive가 없고 개별 다운로드 링크도 확인하지 못했다. Google Drive 도구가 세션에 노출되지 않으며 터미널의 drive.google.com 연결은 CONNECT403/Server envoy다. Drive 도메인 추가 초안은 저장했으나 아직 실행 환경에는 적용되지 않았다. 원본 접근 후 아래 재생은 이용재 쪽에서 실행한다. 팀원에게 재생 검증을 대신 요청하는 절차가 아니다.

## 재생 도구

각 archive에서 해당 실행의 bag 하나를 선택한다. 서로 다른 실행을 한 폴더로 합치지 않는다. 실제 입력 CDR과 기록 시각은 바꾸지 않고 읽기 전용으로 인덱싱하며 원본 SHA-256을 검사한다. 예시는 원본 확보 후 이쪽에서 실행할 명령이다.

```bash
P0_PYTHON=/기존/ROS/python bash scripts/run_recorded_recovery_replay.sh \
  --bag /실제/S3/bag --mode lidar --source-label share_20261111_rec/S3

P0_PYTHON=/기존/ROS/python bash scripts/run_recorded_recovery_replay.sh \
  --bag /실제/AEB14m/bag --mode aeb --source-label share_20261111_rec/AEB14m \
  --start-tick 1008255 --end-tick 1008270
```

LiDAR에는 ego/clock/points/TF·정적TF/route/zones가, Fusion+AEB에는 ego/clock/detections/points/image/CameraInfo/TF·정적TF와 기록된 zone_info가 필요하다. 부족한 토픽을 합성 입력이나 GT로 대신 채우지 않는다.

`ticks.csv`는 각 Ego 틱의 모든 후보·s_start/s_end/lateral_gap, objects 개수와 미발행 여부, Fusion/AEB 진단, 제동 유지·실제 요청 속도, 누락 입력을 저장한다. 프레임 보류는 개수0과 구분한다. 모든 틱을 보류해 빈 목록0을 달성한 것처럼 표시하지 않도록 유효한 비어 있지 않은 출력과 TTC 발생 근거도 확인한다.

`summary.json`/`index.html`에는 bag·소스 해시, 토픽 수량, 틱 범위와 통과/실패/불충분 근거를 남긴다. 실제 기록 검사를 모두 통과한 경우만 `RECORDED_REPLAY_CHECK_PASS`를 출력한다. 합성 자가 검사는 `SYNTHETIC_REPLAY_HARNESS_PASS`로 구분한다.

이 재생은 기록된 헤더를 맞춘 입력 재처리다. 원래 DDS 도착 지연이나 변경된 제어의 차량 궤적·충돌 결과를 재현하지 않는다. 실제 CARLA 재시험과 구분해서 설명한다.

## 전달과 형상

패치는 기존490797a/문서HEAD919e121의 소스에 적용하는 검토본이다. `git apply --check 수정본.patch`로 먼저 차이를 확인할 수 있다. 아직 원격에서 fetch 가능한 새 실행 커밋은 없으며, 이전490797a 설치기를 다시 실행하면 기존 시험 파일로 바뀔 수 있다.

실제 bag 재생 결과를 확보한 뒤 CSV·요약을 로컬 기록에 추가하고 PR 코멘트에 갱신한다. 연구실 확인 전 코드 push 보류 조건은 계속 유지한다.
