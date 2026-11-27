# 11/27 원본 AEB bag 재생

P01에서 원본 부재로 남았던 AEB 재생을 실제 원본으로 완료했다. 구현 코드는 변경하지 않았다. 작업 브랜치는 `feat/yongjae-project-closeout-20261118`, 실행 HEAD는 `5a14c2929341990a2ef3e48ac2508d6375c1ef71`이다. [요청](https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6916006715)의 실제 작성자는 kkjjww62이며 새 알림·원격 커밋·리뷰는 없었다.

## 입력과 출처

Drive `pp_share/pp_runs/integ/share_20261111_replay.tar`를 새 로컬 경로에 다운로드했다. 크기4,748,974,080B, MD5 `47730a55e82442014969fc0f066a8e69`, SHA-256 `1f0d2318c6ab363b073376b1560927f90641aa16e7273bd1501052690bdb7d63` 모두 Drive와 일치했다. 원본 bag은 `/home/jaey/pp_notes/aeb_replay_20261127/raw/closed_s2_d14_aeb_replay_det`에 보존한다. 원본 archive/bag, 빌드 산출물, 인증 정보는 이 결과 폴더에 포함하지 않는다.

원본 clock/ego/TF/static TF/RGB/CameraInfo/LiDAR/detections/zone_info를 입력했다. 기록된 objects·AEB 진단·제어 명령은 입력하지 않았다. Python MCAP 모듈 없이 설치된 rosbag2_py MCAP reader를 실제 사용했다. 설정·제공자·녹화 metadata의 해시와 링크는 [provenance.json](provenance.json)에 있다. 녹화 버전 파일에는 trial `490797a`(대응표 `d6c8dc3`), workspace `869fd2f`가 적혀 있으며 재생 코드 HEAD와 구분한다.

## 실제 검증 결과

- `FULL_SENSOR_RESULT passed`, exit0. 전체4212–4838의627틱, 선택된9개 입력 토픽(동적8개 각627회 + static TF1회) 기록 수와 발행 수가 모두 같다. 모든 입력 barrier/필수 입력 검사 통과.
- 첫 TTC4410에서 마지막4838까지429틱: AEB 응답 누락0·중복0, 모두 speed0/emergency=true. CSV를 별도로 읽어 같은 조건을 다시 확인했다.
- 측정 정지4421(ego s55.9464891m, speed -0.002346066m/s)부터4838까지418틱 `AEB_STOPPED_HOLD` 유지. 문제였던4421–4424도 매 틱 한 번 응답했다.
- TTC 이후 ObjectArray 실제 빈 목록334틱, 미발행92틱, 비어 있지 않은 발행3틱이다. 미발행과 빈 목록을 구분한다. 안전 TTC3틱이 없어 hold 해제 이벤트는0이다.
- 스쿨존 기록 속도의30km/h 초과0틱. 이는 고정 녹화 궤적의 속도다.
- 판단 Python47개의 실행 해시와 import14개를 확인했고 입력 MCAP의 재생 전후 해시가 같다. 임시 SQLite index는 정상 삭제됐다. 기존 빌드/단위검사는 소스 무변경으로 재사용했다.

[summary.json](summary.json), [627행 CSV](ticks.csv), [실행 진행 로그](execution.log)를 함께 저장했다. 이전 S3 재생·준비 smoke 결과와 함께 P01의 원본 AEB 대기를 해소한다.

## 실행 명령

저장소 루트에서 실행했다. output-root는 새 경로여야 하므로 재실행할 때 끝 경로를 바꾼다. 위 runtime 제공자는 control `b9975a4`에서 준비했던 기존 자료다.

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export PYTHONPATH="$PWD/src/pp_planning:$PWD/src/pp_tracking:$PWD/src/pp_safety:/home/jaey/pp_notes/closeout_20261118/runtime/src/pp_integration:${PYTHONPATH:-}"
export ROS_LOG_DIR=/home/jaey/pp_notes/aeb_replay_20261127/ros_logs
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/scripts/fastdds_local.xml"
RECORDED_REPLAY_DOMAIN_ID=99 bash scripts/run_full_sensor_replay.sh \
  --bag /home/jaey/pp_notes/aeb_replay_20261127/raw/closed_s2_d14_aeb_replay_det \
  --mode aeb --working-tree --stopped-hold-audit \
  --output-root /home/jaey/pp_notes/aeb_replay_20261127/aeb_full
```

이 검사는 원본 DDS 도착 순서/지연, 새 차량 궤적, 충돌 회피, 범퍼 여유, Supervisor latch의 폐루프 해소를 검증하지 않는다. P05의 same-run 외곽/전체 pipeline monotonic 계측 자료, A/B와 크리프 격자의 CARLA 시험은 남아 있다. 이번 작업은 로컬 결과 저장까지이며 커밋·푸시·PR 댓글은 만들지 않았다.
