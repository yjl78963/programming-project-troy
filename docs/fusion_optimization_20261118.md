# Fusion 처리시간 분해와 보수적 최적화 — 2026-11-18

기준 체크포인트 `8b5d2168040d6e96b77f87cd7720713051ced591`에서 재개했다. 전체 ROS 7패키지 빌드를 마치고, 변경 후 pp_tracking 빌드도 통과했다. 원본 bag이나 CARLA 폐루프는 실행하지 않았다.

## 변경과 보존한 의미

`fusion_ros_adapter.xyz_points`는 검증된 point record 하나를 Struct.iter_unpack으로 한 번에 읽는다. XYZ의 필드 순서·혼합 FLOAT32/FLOAT64·엔디안·필드/point/row 패딩을 처리한다. 기존 layout validator, Python float tuple 출력, 중복점과 NaN/Inf 원문은 보존한다.

`fusion_distance_core.fuse`는 이미 검증한 중복점의 finite 검사를 반복하지 않고, base 좌표의 기존 높이·거리 조건을 통과한 점에만 광학 변환을 한다. 선택된 점의 연산 순서와 포함/제외 경계·지지점 개수·불확실/부분 객체·publish/timeout 정책은 변경하지 않는다. 과도한 계산의 0.4초 deadline은 그대로다.

측정기는 decode, core_update, projection_support, finish_publish의 perf_counter_ns 및 thread_time_ns를 기록한다. core_update는 projection_support를 **포함**하므로 더하지 않는다. 한 drain에서 재호출되는 구간은 합산한다. DDS/입력 대기·앞선 drain 시도·검출·Risk·제어는 포함하지 않는다.

## 실제 측정

각 경우 warmup2 뒤 중복점 입력12프레임, unique 입력5프레임을 순차 주입했다. 작은 표본이므로 이 p95는 최대값과 같다. 실행 환경 변동을 포함하는 관측치이며 보장된 WCET가 아니다.

| 합성 cloud | 점 수 | 기준 final-drain p95 ms | 최종 p95 ms |
|---|---:|---:|---:|
| 동일 배경점 반복 | 1,000 | 14.634154 | 6.739670 |
| 동일 배경점 반복 | 10,000 | 44.188510 | 11.623694 |
| 동일 배경점 반복 | 50,000 | 159.403639 | 24.705362 |
| 서로 다른 높이 탈락점 | 1,000 | 29.529904 | 20.679346 |
| 서로 다른 높이 탈락점 | 10,000 | 115.538176 | 77.672567 |
| 서로 다른 높이 탈락점 | 50,000 | 608.108231 | 327.227917 |

unique의 원본 수치는 `fusion_unique_optimized_stages.json`에 저장했다. unique5만점은 여전히 50ms를 넘는다. 기준은 5/5 COMPUTE_DEADLINE, 최적화 후는 5/5 PUBLISHED로 관측됐다. 같은 계산이 기존 deadline 안에서 끝난 결과이며, 전체20Hz나 실제 제동 성능 통과가 아니다. 중복점 입력은 측정기에 저장한 tick/frame·객체 ID/위치/속도/거리/신뢰도/age/지지점과 상태/진단 필드가 기준과 정확히 일치했다. CDR 전체 바이트 비교는 이 profile의 범위에 포함하지 않았다.

## 검증과 재현

신규 decoder5건(96개 layout 조합 포함), 기존 geometry/tracking core60건, 고정 seed의 checkpoint support 결과/예외 비교1,000장면, 최종 Fusion ROS15건·통합 회복14건·발표 ROS4건을 통과했다. malformed/누락/TF/clock/계산 deadline 및 부분 관측→AEB→Supervisor 회복을 포함한다. `results/closeout_20261118/fusion_final_regressions.json`과 비교 JSON에 출처·해시를 저장했다.

진행 기록의 Humble/install/PYTHONPATH/domain99 환경을 사용한다.

```bash
/usr/bin/python3 -m unittest discover -s src/pp_tracking/test -p test_fusion_xyz_decode.py -v
/usr/bin/python3 scripts/check_fusion_projection_equivalence.py --output /새경로/equivalence.json
/usr/bin/python3 scripts/profile_current_fusion.py --frames 12 --reference-decoder --reference-projection --output /새경로/before.json
/usr/bin/python3 scripts/profile_current_fusion.py --frames 12 --output /새경로/after.json
# 서로 다른 배경점 부하는 위 두 profile 명령에 --unique-points 추가
```

처음4개 stage 결과는 decoder만 바꾼 중간 측정을 포함한다. 각 결과의 source_sha256으로 당시 소스를 구분한다. checkpoint reference 옵션은 로컬 Git의 위 기준 SHA에서 fuse 함수만 읽어 비교하며 운용 노드에서는 사용하지 않는다.

## 남은 P09

unique cloud의 base 변환/높이/거리 계산이 여전히 병목이다. 다음 후보는 검증된 strided XYZ와 batch projection이지만, 채택 전 scalar와 중복점·경계·부동소수점·클러스터 의미의 동등성을 확인해야 한다. 실제 센서 분포/도착 순서 bag과 연구실 환경의 profiler를 먼저 확보한다. 중복 또는 지면밖 합성 입력으로 전체20Hz를 완료 처리하지 않는다. P05의 same-run 전면 geometry와 전체 pipeline monotonic 계측은 이 부분 처리시간으로 대체할 수 없다.
