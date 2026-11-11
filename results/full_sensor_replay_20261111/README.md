# 11/11 추가된 재생용 bag 2개 — 실제 ROS 재생 결과

**S3 통과, 기준 A 14 m는 응답 누락 기준 미통과.** 원본 입력과 `fe5c7f7` 판단 코드를 고정해 재생했다. 정지가 확인된 4421틱에서 AEB hold가 `STOPPED`로 해제되면서 응답이 사라지는 경로를 확인했다. 판단 코드는 바꾸지 않고 실패를 기록한다. 기존 네 bag의 통과 결과는 보존한다.

| 새 bag | 실제 재생 범위 | 요청 기준 측정값 | 판정 |
| --- | --- | --- | --- |
| `closed_s3_prop_replay_det` | 850–1679, 830틱 | ID 9, 확정 997–1505의 509틱에서 s_start=52, s_end=58, gap=0.4915763855911801 m 유지 | 통과 |
| 같은 S3의 승합차 옆 통과 | 1100–1505, 406틱, ego s=52.714061–60.974960 m | gap 0틱=0, 후보 누락=0; 1506/ego s=61.006519 m에서 정상 후보 만료 | 통과 |
| `closed_s2_d14_aeb_replay_det` | 전체 4212–4838, 627틱; 첫 TTC→정지 4410–4421 포함, 12틱 | 빈 objects 0, 미발행 9, AEB 응답 누락 1(4421) | **미통과** |
| 같은 AEB의 지정 연장 구간 | 첫 TTC 4410→4424 포함, 15틱 | 빈 objects 0, 미발행 12(4413–4424), AEB 응답 누락 4(4421–4424) | **미통과** |

S3 확정 시 ego s=32.567107759 m다. 후보는 확정부터 요청된 통과 구간 끝까지 동일 ID·범위·간격을 유지한다. 61 m 이후의 정상 rear-buffer 만료를 후보 소실 실패로 세지 않았다. gap 기준 밖의 초기 확정을 건너뛰어 통과 후보를 고르는 방식도 쓰지 않았다.

## AEB의 실제 시작·정지·해제

| 사건 | 틱 | 기록된 ROS stamp(ns) | ego 속도(m/s) | 새 출력·근거 |
| --- | --- | --- | --- | --- |
| 첫 emergency 정지 요청 | 4407 | 72564844621 | 8.0115911124 | `AEB_UNCONFIRMED_OBJECT_STOP` |
| 첫 TTC 제동 | 4410 | 72714844623 | 7.7039481503 | TTC=0.3365390381 s, `AEB_TTC` |
| 이후 유효 TTC | 4411 / 4412 | CSV 참조 | CSV 참조 | 0.3119673299 / 0.3047015618 s |
| 측정 정지·hold 해제·첫 실패 | 4421 | 73264844631 | -0.0023460661 | ego s=55.9464891003 m, hold=`STOPPED`, objects 미발행, AEB `REPLY_DEADLINE:OBJECTS`, 응답 없음 |
| 요청한 최종 검사 틱 | 4424 | 73414844634 | -0.0119674005 | objects 미발행, AEB 응답 없음 |

4410–4420의 **이동 중 11틱은 모두 제동 유지**: 빈 objects 0, 응답 누락 0, 새 speed request=0 m/s·emergency=true. 4421에서 `abs(raw speed)<0.1`이므로 기존 hold 해제 조건은 충족한다. 해제 근거는 속도 조건이며 안전 TTC 3틱 조건이 아니다. 그러나 정지 틱을 포함한 응답 누락 0 기준과 4424까지의 연장 기준은 충족하지 않는다. hold 해제가 허용되는 시점과 응답이 있어야 하는 계약을 구분해 기록했다.

Fusion은 4413–4424를 위치 미확인 또는 짧은 검출 gap으로 보류한다. 4421의 상태는 `UNLOCALIZED_DETECTIONS_WITHHELD:((0, 'AMBIGUOUS_DEPTH'),)`다. AEB는 objects deadline으로 result=None을 받고, 정지 조건으로 hold가 inactive가 되어 대체 정지 Result도 만들지 않는다. 따라서 마지막 publish 조건에 도달하지 못한다. 코드 경로는 [BrakeHold](../../src/pp_safety/pp_safety/aeb_brake_hold.py), [PartialObservationAeb.status](../../src/pp_safety/pp_safety/partial_aeb_trial.py), [AebNode.drain](../../src/pp_safety/pp_safety/aeb_node.py)다.

재생 도구에서 입력 수·동일 헤더·TF 준비·노드 캐시 준비를 모두 확인했다. 단독 재생을 포함한 AEB 두 실행의 627행 CSV는 바이트 단위로 같다([반복 검사](aeb_repeat_check.json)). 입력 누락이나 수집 타이밍으로 이 실패를 숨기지 않는다. 후속 판단 코드에서는 **정지 + 객체 미확인** 상태에도 알려진 응답을 내는 정책을 정한 뒤 재검사해야 한다. 이번 요청의 고정 판단 버전은 그대로 보존했다.

## 원본·버전·입력 근거

Drive `pp_share`에서 요청한 두 파일만 내려받아 원격 크기·MD5와 일치함을 확인했다. 기존 자료를 덮어쓰지 않았다. [다운로드 검증](downloads.json), [archive 전체 member·SHA-256](archive_inventory.json).

| 상대 경로 | bytes | Drive=local MD5 |
| --- | ---: | --- |
| `pp_runs/integ/share_20261111_replay.tar` | 4,748,974,080 | `47730a55e82442014969fc0f066a8e69` |
| `pp_runs/integ/c322_more_20261111.txt` | 29,692 | `2d10f852f0d98256a5f41b3540f0f8be` |

원본은 `/workspace/drive_data/pp_runs/integ/`에 보존한다. 추출본은 `/workspace/analysis_report/extracted/share_20261111_replay.tar/`이고 bag 이름과 동일한 하위 폴더에 MCAP·metadata가 있다. 원본 tar·MCAP은 Git에 넣지 않는다.

| 실행 | 녹화 시작(KST, MCAP log time) | 토픽 / 메시지 수 | 기록 시간 |
| --- | --- | --- | --- |
| `closed_s3_prop_replay_det` | 2026-11-11 12:19:59.344024 | 19 / 12,452 | 424.479386141 s |
| `closed_s2_d14_aeb_replay_det` | 2026-11-11 12:27:16.659087 | 20 / 9,551 | 352.546641909 s |

[bag_inputs.json](bag_inputs.json)은 실제 MCAP summary의 전체 토픽·수, 최초 CameraInfo·정적 TF·센서 frame·map 값을 포함한다. [검사 코드](evidence/inspect_new_bag_inputs.py)와 원본 metadata도 보존했다. 정적 TF는 두 bag 모두 `base_link→lidar_top`, `base_link→camera_front→camera_front_optical`을 직접 기록했다.

- **녹화 조건:** 팀원 보고 control `c322bd0`, 설치 trial `490797adc00d41da5b64b7ca03b48ee6fe35d556`, `integration_recovery` 끔. S3는 `method:=proposed conf:=0.7 response_grace:=true occlusion_creep:=true occluder_source:=map`, AEB는 `method:=aeb conf:=0.7 response_grace:=true`. [archive 버전 원문](evidence/replay_version_20261111.txt) 첫 줄은 통합 workspace HEAD `869fd2f`로, control pin과 별도 기록이다. [버전 파싱](recording_version.json).
- **재생 판단 버전:** `fe5c7f71044b6075a42b0c3632b164a4b0fbe182`. 독립 실행 clone의 실제 Git HEAD도 이 SHA였다. planning/tracking/safety Python 47개와 실제 import 경로를 검증했다. 설정 포함 기존 48개 파일의 전후 해시도 동일하다([source_manifest.json](source_manifest.json)).
- **재생 옵션:** recovery 노드를 직접 선택하여 `p0_trial:=true response_grace:=true integration_recovery:=true`의 해당 노드 조합을 검사했다. S3 `occluder_source:=lidar`, `lidar_sparse_recovery=true`; AEB `ego_speed_negative_tolerance=0.2`, `max_tilt=max_yaw_rate=0.05`, 기존 TTC 1.5 s, Fusion timeout 0.4 s / freshness 0.3 s. 전체 launch·Supervisor·CARLA를 실행하지는 않았다.
- **재생 도구:** 이전 `8d7d3d0`의 Replay에 동일 stamp 진단 이력을 추가하고, full-sensor 입력 프로필·준비 barrier·최종 출력 수집·두 검사 창 판정을 추가했다. `src/` 판단 코드 변경은 없다. 실행 당시 도구 해시는 각 bag summary에 있다.

### 실제 사용한 입력

| 입력 | S3 후보 재생 | AEB 재생 |
| --- | ---: | ---: |
| `/clock`, `/tf`, `/ego/state`, `/ego/lidar/points` 각각 | 830 | 627 |
| `/tf_static` | 1 | 1 |
| `/map/route`, `/map/zones` 각각 | 1 | bag에 있으나 해당 노드 직접 구독 안 함 |
| `/ego/camera/front/image_raw`, `/ego/camera/front/camera_info`, `/perception/detections` 각각 | 해당 노드에 불필요 | 627 |
| `/planning/zone_info` | 새 후보 노드의 출력 | 627, 같은 bag의 구역·제한속도 문맥 |

선택한 모든 입력의 기록 수와 재발행 수가 일치하고 전체 틱의 barrier·입력이 준비됐다. AEB의 `zone_info`는 기록 문맥을 사용하므로 map 제공 노드까지 새로 검증했다는 뜻은 아니다. 기록된 objects·AEB 요청/진단·control 출력은 재생하지 않았다. 개별 summary의 `recorded_decision_outputs_as_inputs=false`도 이 outputs 범위를 의미한다.

원래 RGB를 포함한 `PartialObservationFusion`을 사용했으며 metadata-only Fusion, 가짜 이미지, 파생 clock, 다른 실행의 보조 문맥은 사용하지 않았다. CDR 메시지 값은 보존하되 ego 헤더 기준으로 정렬하므로 원래 DDS 도착 지연을 재현하지 않는다. 기록된 ego 궤적은 고정되어 있고 새 판단의 실제 충돌 회피·재출발 성공을 증명하는 CARLA 폐루프 시험은 아니다.

## 결과 파일·재실행

- [S3 전체 830틱 CSV](s3/ticks.csv), [자동 요약](s3/summary.json), [실행 로그](s3/replay.log).
- [AEB 전체 627틱 CSV](aeb/ticks.csv), [첫 TTC→4424의 15틱 CSV](aeb/first_TTC_through_4424.csv), [첫 제동 전후 CSV](aeb/first_brake_through_stop_context.csv), [자동 요약](aeb/summary.json), [실행 로그](aeb/replay.log).
- [첫 AEB 실행 CSV](aeb_first_run/ticks.csv), [첫 실행 요약](aeb_first_run/summary.json), [반복 결과 일치 검증](aeb_repeat_check.json).
- [전체 기계 판독 요약](summary.json), [실제로 실행한 정확한 명령·폴더·종료 코드](commands.json), [Ubuntu 22.04 실행 절차](../../docs/full_sensor_replay_20261111.md).
- [ROS 8패키지 빌드 성공 로그](build.log), [판정기 회귀 10개 통과 로그](criteria_tests.log), [실행 환경](environment.txt).

CSV의 `stamp_ns`는 ROS 시뮬레이션 시각이다. 미발행은 `objects_publish_state=미발행`, `objects_count` 공란, `objects_count_display=해당 없음`으로 표현한다. 실제 빈 ObjectArray는 개수 0과 `빈 목록 발행`이다. `aeb_response_missing`은 별도 필드이며 상태 진단 수신과 speed request 수신을 혼동하지 않는다. S3에는 후보 전체 배열과 지정 후보 ID·s_start·s_end·lateral_gap을 함께 남긴다.

스쿨존 기록 속도 기준: S3 686틱 중 30 km/h 초과 0, 최대 29.6109625002 km/h; AEB 540틱 중 초과 0, 최대 29.6109544792 km/h. 이는 기존 ego 입력 속도에 대한 값이다.

비교용 [c322 로그 원문](evidence/c322_more_20261111.txt) 303–304행은 **별도 과거 실행** `video_s2_d14_aeb_c322`의 최소 거리 2.62 m와 충돌 틱 32621을 기록한다. 이를 이번 재생에서 새로 측정한 충돌·최소 거리로 인용하지 않는다. 로그 SHA-256은 `fe6b9895a33fb3739ce5f96d02a911034f469457487b930db8838601385051e9`다. archive에 있던 [원래 검사 기록](evidence/original_replay_check_20261111.txt)도 새 노드 출력과 구분해 보존한다.

11/10 AEB audit의 **273054–273070은 판정 불가**다. 팀원 확인 결과 원래 실행에는 LiDAR·TF가 없었고 보완 full/raw bag도 없다. 이번 새 실행은 과거 실행의 대체 증거가 아니므로 그 판정을 갱신하지 않는다. 기존 결과 42개와 후속 결과 26개는 8d7d3d0과 바이트 단위로 같다([보존 검사](preserved_old_results.json)).

현재 남은 작업은 정지 상태의 미확인 입력에 대한 AEB 응답 계약 검토, 수정 버전의 동일 bag 재검사, 김재원의 동일 버전 CARLA 재시험 및 기준 A 14 m 새 녹화다. 발표 반영은 CARLA 재시험 통과 후 결정한다. 최종 전달 커밋은 `git log -1 --format=%H -- results/full_sensor_replay_20261111`와 PR #3 결과 코멘트에서 확인한다.
