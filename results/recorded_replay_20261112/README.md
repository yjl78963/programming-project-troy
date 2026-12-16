# 실제 bag 재생 결과 — 11/12 전달 버전

**4건 조건부 통과, 1건 입력 부족으로 판정 불가.** 새 ROS 출력으로 판정했다. 원격 push·CARLA 재시험·발표 반영은 하지 않았다. 자세한 변경·Ubuntu 명령은 [실행 문서](../../docs/recorded_replay_20261112.md)를 따른다.

브랜치 `fix/recorded-replay-20261112`, 복원 기준 `919e121`, control `c322bd0`, trial `490797a`. 결과 커밋: `git log -1 --format=%H -- results/recorded_replay_20261112`. [소스 SHA-256](source_manifest.json)으로 재생 때의 파일과 같은 버전인지 확인할 수 있다.

| 원본 archive / 기록 | 실제 확인 범위 | 결과 |
|---|---|---|
| `share_20261111_rec.tar/closed_s2_d14_aeb_rec_det` | 443틱; 1008255–1008270 빈 목록 0틱, 보류 10틱 전부 제동 | [조건부 통과](latest_aeb/summary.json) / [CSV](latest_aeb/ticks.csv) |
| `share_20261110_aeb_audit.tar/closed_s2_d14_aeb_audit_det` | 511틱 입력 조사; 273054–273070 17틱의 Fusion 출력은 재생 불가 | [판정 불가: 동일 실행 LiDAR·정적 TF 없음](aeb_audit/summary.json) / [CSV](aeb_audit/ticks.csv) |
| `share_20261110_lidar.tar/closed_s3_prop_lidar_det` | 1120틱 전체; ID 12, 확정 36024–36987, s 52–58 m, gap 0.458664981 m, gap 0인 틱 0 | [조건부 통과](old_s3/summary.json) / [CSV](old_s3/ticks.csv) |
| `share_20261111_rec.tar/closed_s3_prop_rec_det` | 1200틱 전체; ID 9, 확정 1004629–1005681, s 52–58 m, gap 0.491576386 m, gap 0인 틱 0 | [조건부 통과](latest_s3/summary.json) / [CSV](latest_s3/ticks.csv) |
| `share_20261111_rec.tar/closed_s2_d14_prop_rec_det` | 689틱 전체; ID 9, 확정 1011179–1011720, s 52–58 m, gap 0.491576386 m, gap 0인 틱 0 | [조건부 통과](latest_proposed14/summary.json) / [CSV](latest_proposed14/ticks.csv) |

ID는 재생별 추적기 초기화와 클러스터 구성에 따라 새로 부여된다. 원본의 ID 4를 강제로 넣지 않았으며, 표의 ID가 각 재생에서 최초 확정 이후 끝까지 유지되는지 검사했다. 지도 gap 0.45 m 대비 차이는 구 S3 0.008665 m, 최신 S3·S2 0.041576 m이며 s 구간 차이는 모두 0이다.

모든 원본 archive는 `/workspace/drive_data/pp_runs/integ/` 아래다. [입력 추출 명세](input_manifest.json)에 archive/member/크기/해시를 보존했다. 원본 65개, 8,009,382,513 byte 전부 SHA-256이 작업 전과 같다([검증](drive_preservation.json)). 원본 bag은 커밋하지 않았다.

AEB: 최초 제동 요청 **1008255** (`AEB_UNCONFIRMED_OBJECT_STOP`), TTC hold 시작 **1008258**, TTC 0.343582 → 0.313357 s. **1008261–1008270**은 미발행이며 빈 메시지가 아니다. 10틱 모두 속도 요청 0, emergency=true, 안전 TTC 연속 수 0이다. 제동 해제는 **1008367**, 원래 측정 속도 **0.0776129068 m/s**, 이유 **STOPPED**다. 이 bag에서는 안전 TTC 3틱 해제 경로가 발생하지 않았고 별도 ROS 검사에서 검증했다.

스쿨존 30.0 km/h 초과는 조사한 다섯 기록 모두 **0틱**이다. 분모와 틱별 값은 [요약](summary.json)과 CSV에 있다. audit의 속도 집계는 기록된 ego 입력 조사일 뿐 Fusion/AEB 통과를 뜻하지 않는다. 새 제어로 차량을 움직인 결과가 아니다.

조건부 문맥: 주 bag에 없는 route/zones/CameraInfo는 11/05의 실제 녹화 상수에서 가져와 route_s·TF 기하 일치를 확인했다. clock은 기록된 ego stamp에서 만들었다. 최신 AEB는 기록된 detections를 사용하고 이미지 픽셀을 만들지 않는 재생 전용 adapter를 썼다. 원래 DDS 지연·새 차량 궤적·충돌 회피는 검증하지 않았다.

CSV `objects_state`: `not_emitted`+개수 공란=미발행, `empty`+0=빈 메시지, `not_applicable`=LiDAR 전용, `not_run_missing_recorded_inputs`=입력 부족. `candidates` 열에는 모든 후보와 정지 확정 여부가 있다.

최초 실패를 [first_attempt](first_attempt/)에 보존했다. AEB 1008268·1008270의 detector gap, S3 1004715–1004719의 가시 폭 변화, S2 1011230 이후 저높이 점 병합을 보완한 뒤 최종 실제 입력을 다시 재생했다.

검증: 제동/마스크 35 pure +9 ROS, recovery 30 pure +14 ROS, 기존 기본 회귀 48, colcon 8 package 통과. [로그](checks/) 참조.

팀원 재시험: 같은 결과 커밋으로 S3, S2 4.5/14 m proposed·LiDAR, 기준 A 4.5/8/14 m, R1/R2를 CARLA에서 확인한다. B 항목 재출발 정책은 미변경이다. 발표 반영은 재시험 통과 뒤 결정한다.
