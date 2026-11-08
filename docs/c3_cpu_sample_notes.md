# D48 C3 배치·CPU 샘플 추론

D47 사용자 결과는 core_trial_ready=true다. 입력 bag과 필수 토픽은 준비됐지만 C3 모델이 지정 경로에 없고, 기존 detection.yaml은 YOLO11n/conf 0.25·CUDA/FP16이다. 실제 Python은 torch 2.5.1+cpu다. pp_integration도 아직 설치되지 않았으나 모델 호환 검사는 이 패키지 없이 먼저 진행할 수 있다.

## 먼저 필요한 파일

검토한 `pp_models-20261107T143203Z-1-001.zip` 또는 `carla_c3_v1.pt`를 **Ubuntu의 ~/Downloads**에 둔다. Windows 쪽 다운로드 폴더에만 있는 경우 Ubuntu로 전달해야 한다. 스크립트는 ~/pp_models·~/Downloads·~/다운로드의 지정 이름만 제한적으로 찾는다. 다른 위치는 `--model-source /절대/경로`로 지정한다. Drive 다운로드나 패키지 자동 설치를 수행하지 않는다.

ZIP에서 `pp_models/carla_c3_v1.pt`의 바이트만 읽고 파일 크기 5,605,594와 SHA256 `ef2e6fe4712e7d8cf3b3f1d1a02fc4f1e477845d972452670aecbb89aed98c41`을 검증한다. 다른 ZIP 항목은 추출하지 않는다. 검토한 모델만 `~/pp_models/carla_c3_v1.pt`에 배치하며, 기존 다른 내용의 C3 파일이 있으면 덮어쓰지 않고 중단한다. YOLO11n은 바꾸지 않는다.

## 실행과 범위

새 검증 커밋의 설치기를 실행한 뒤 다음 명령을 사용한다.

```bash
cd ~/programming-project-troy
bash scripts/run_c3_cpu_sample.sh
```

기본 bag은 `~/pp_bags/20261103_S2_d25m_vp2_seed1`이다. 저장된 전체 Ego를 stamp로 색인하고, 첫·중간·마지막 영상 기본 3장만 실제 C3로 추론한다. 영상/Ego 대응, RGB/BGR와 행 패딩, 출력 좌표·클래스·점수, 원본 파일 정체성/설정 보존을 검사한다. GT 라벨을 사용하거나 정확도를 계산하지 않는다.

CPU·FP32(half=false), conf=0.6, imgsz=1280과 기존 IoU/박스 필터를 사용한다. 기존 detection.yaml을 수정하지 않고 결과 폴더의 `detection_c3_cpu_trial.yaml`에 시험 설정을 저장한다. 이 파일을 만들었다고 기존 launch가 자동으로 C3를 선택하는 것은 아니다. D47을 다시 실행하면 기존 설정 항목은 계속 pending일 수 있다.

Ultralytics 8.3.228·torch 2.5.1+cpu·numpy 1.26.4에서 실제 검토 모델의 로딩/추론을 클라우드에서 확인했다. 합성 MCAP 7장 중 3장을 추론했고 원본 보존·잘못된 해시 거부·ZIP/영상 경계 검사 10개가 통과했다. 이후 사용자 실제 MCAP의 첫·중간·마지막 샘플 3장도 통과했다. [사용자 확인 기록](results/day48_c3_cpu_sample_user_report.json). 전체 영상 추론은 [D49](c3_detection_cache_notes.md)로 이어간다. 체크포인트의 기록 버전 8.4.202가 달라도 이번 조건에서 로딩된 사실과 다른 입력/환경의 호환 보장은 구분한다. 패키지를 업그레이드하지 않았다.

출력은 `~/pp_notes/day48/c3_cpu_sample_*/`의 index.html·summary.json·별도 시험 YAML과 LOG_FILE이다. 통과 표시는 `C3_CPU_SAMPLE_CHECK_PASS`, status=passed, sample_count=3이다. 파일이 없으면 `C3_CPU_SAMPLE_CHECK_NEEDS_MODEL`과 찾을 경로를 보고하며 검사를 통과한 것으로 처리하지 않는다.

bag은 읽기만 하며 ROS bag play나 제어 노드를 시작하지 않는다. 모델을 배치하고 작은 수의 영상을 추론하는 검사다. 전체 bag 추론·실시간 20Hz·Fusion 위치/속도·CARLA 폐루프 성공을 뜻하지 않는다. 지면/발·속도 미확정·부분 객체/양보 해제 제안은 기존처럼 미적용이며 pp_integration 연결도 후속이다.
