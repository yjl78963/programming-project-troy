# D50 C3 단일 재생 bag 준비

D49 사용자 결과는 원본/처리/저장/재읽기 모두 294개, 빈 검출 265개, 검출된 29프레임에서 31박스다. D48 샘플 3개와 코드·입력 해시 연결, 첨부 HTML의 정확한 재생성을 확인했다. CPU predict 평균 195.84ms, p95 225.12ms이며 전체 20Hz 또는 정확도 검증 결과가 아니다. 클라우드에는 사용자의 cache MCAP/frames.csv가 업로드되지 않았으므로 실제 캐시 바이트 재검사는 D50 노트북 실행에서 한다.

다음 단계는 원본 센서·지도·TF·clock과 검출 캐시를 **하나의 MCAP**으로 결합하는 것이다. 후속 통합에서 사용할 입력을 준비한다. 원본 두 bag을 별도 player로 돌려 시각이 어긋나거나 clock/Ego가 중복되는 구성을 피할 수 있다.

## 실행

검증 커밋의 추가 파일 설치 뒤 실행한다. C3 추론 재실행이나 모델 설치는 없다.

```bash
cd ~/programming-project-troy
bash scripts/run_c3_replay_bag.sh
```

최신 `~/pp_notes/day49/c3_detection_cache_*/summary.json`의 PASS 결과를 선택한다. 특정 결과는 `--proof /경로/summary.json`으로 지정한다. 해당 결과 폴더의 `frames.csv`, `detections_bag/`와 원래 D48 summary, 원본 source bag이 그대로 있어야 한다. 원본·캐시를 옮겼으면 JSON/CSV를 편집해 우회하지 않는다.

기본 출력은 `~/pp_notes/day50/c3_replay_bag_*/`이다. 원본 약 885MB를 별도로 복사하므로 **약 1GB의 추가 여유 공간**이 필요하다. 실제 디스크 여유가 원본+캐시 크기와 64MiB 여유분보다 작으면 중단한다.

## 검사와 출력

- D49/D48 summary 연결, D49 생성기·D48 검사기·검출 후처리·원래 detection.yaml의 SHA를 검사한다.
- cache provenance와 summary가 일치하고, MCAP/metadata SHA 및 CSV의 CDR SHA·기록 시각·tick/stamp·빈 검출 수가 맞는지 확인한다.
- source와 D49 원본 해시가 일치해야 한다. 영상/Ego/검출을 tick/stamp로 대조하고 실제 영상 data SHA도 비교한다. camera_info·LiDAR·clock은 같은 프레임 집합을 중복·누락 없이 가져야 한다.
- source의 기록 시각과 CDR 바이트를 그대로 복사한다. 검출은 그 영상과 같은 기록 시각에 넣는다. source의 TF·지도·clock을 보존하며 별도 clock/Ego를 생성하지 않는다.
- 모든 출력 토픽의 순서 있는 CDR+기록 시각 스트림 해시, 개수, QoS를 다시 읽어 대조한다. 원본 파일도 종료 시 다시 해시 검사한다.

허용 source 토픽은 `/clock`, `/ego/state`, 카메라 image_raw/camera_info, LiDAR points, `/tf`, `/tf_static`, `/map/route`, `/map/zones`, `/map/static_obstacles`다. 여기에 `/perception/detections` 하나를 결합한다. actor GT·sim/events·기존 판단/제어는 출력에 포함하지 않는다. GT 메시지를 읽거나 역직렬화하지 않는다. 기록된 sim/fault가 1개 이상이면 별도 고장 재생 정책이 필요하므로 중단한다.

현재 원본의 예상 결과는 **11개 토픽, 총 2,062메시지**다. clock/Ego/image/camera_info/LiDAR/tf/detections가 각각 294개, 정적 TF·route·zones·static_obstacles가 각각 1개다. 검출 294개 안에는 빈 검출 265개가 포함된다.

통과: `C3_REPLAY_BAG_PASS`, `status=passed`, `source_frames=aligned_detection_frames=294`. 출력은 `index.html`, `summary.json`, `replay_bag/`의 MCAP·metadata·`c3_replay_provenance.json`이다. 실패하면 partial bag과 FAIL summary가 남으며 통과 입력으로 선택하면 안 된다.

원본 토픽 QoS를 그대로 보존한다. 검출 토픽은 원본 Ego의 offered QoS를 사용하고 이 선택을 summary에 기록한다. 동일 기록 시각의 메시지 순서가 DDS 콜백 실행 순서를 보장하지는 않는다. 이번 명령은 ROS 노드나 bag play를 시작하지 않는다. 실제 전달·Fusion/Risk/제어·평지/발 가정·양보 해제·20Hz·CARLA 폐루프는 후속 검증 범위다.

후속은 이 단일 입력으로 격리된 ROS 도메인에서 전달과 Fusion readiness를 먼저 확인하는 것이다. 기존 detector와 별도 source player는 함께 실행하지 않는다. 정상 객체/위치/속도나 빈 장면을 이 준비 결과만으로 확정하지 않는다.

## 클라우드 확인

ROS Humble/Python 3.10에서 합성 영상 7개와 이전 C3 추론으로 만든 빈 검출 캐시, 합성 센서·지도·TF·clock을 사용했다. 11토픽/53메시지 결합과 실제 실행기 HTML·JSON·완료 표시를 확인했다. 입력/캐시/시각/QoS 변경 거부를 포함한 검증 결과는 [검증 기록](results/day50_c3_replay_bag_cloud_verified.json)에 있다. 사용자 원본 294프레임 실행은 포함하지 않는다.


## 사용자 실행 확인

D50 업로드의 status=passed, 294프레임·11토픽·2,062메시지, 기록된 CDR/시각/QoS 보존과 D49 입력 해시 연결, 정확한 HTML 일치를 확인했다. [사용자 보고서](results/day50_c3_replay_bag_user_report.json). 사용자 replay MCAP은 업로드되지 않아 클라우드 독립 재읽기·재생을 수행한 것은 아니다. 다음 우선 작업은 사용자 전달한 연구실 요청의 [AEB와 발표 전 최소 수정 3개](presentation_fixes_handoff.md)다.
