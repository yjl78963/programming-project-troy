# 현재 노트북의 별도 CUDA 환경 준비

사용자 환경 수집 결과: Ubuntu 22.04.5, RAM 31.12GiB, 여유 공간 141.06GiB, GTX 1650 Ti 4096MiB, 드라이버 580.178.04. 기존 Python 3.10.12의 torch 2.5.1+cpu에는 CUDA가 없다. C3 모델은 검토한 SHA256과 일치하며 CARLA SDK는 없다. CARLA 서버는 일반 설치 위치에서 찾지 못했지만 전체 디스크 검색은 아니다. [사용자 확인 기록](results/aeb_runtime_context_user_report_2026-11-09.json).

다음은 기존 detector_cpu를 유지하며 새 가상환경을 만드는 단계다. 새 경로는 매번 `~/pp_venvs/detector_gpu_aeb_*/`로 만들고 현재 CPU 가상환경 안이나 저장소 안에는 설치하지 않는다. 현재 NVIDIA 드라이버를 그대로 사용한다.

## 설치 및 검사

고정 배포 커밋의 prepare_aeb_gpu_environment.py를 /tmp 새 파일로 꺼내 실행한다. 입력은 방금 받은 환경 보고서의 SHA256이다. `~/pp_notes/aeb_runtime_context/context_*/summary.json` 중 그 해시와 일치하는 파일 하나를 선택하며, 이전 48개 검사 자료와 소스/모델 해시를 다시 대조한다. 48개 ROS 시험을 재실행하지 않는다.

| 항목 | 고정 버전 |
|---|---|
| Python | Ubuntu /usr/bin/python3, 3.10 x86_64 |
| torch | 2.5.1+cu121 |
| torchvision | 0.20.1+cu121 |
| Ultralytics | 8.3.228 |
| NumPy / OpenCV | 1.26.4 / 4.10.0.84 |
| CARLA 클라이언트 | 0.9.15 |

PyTorch·torchvision CUDA 휠과 CARLA 클라이언트 휠은 공식 배포의 Python 3.10 Linux URL과 SHA256을 고정했다. 다른 패키지는 공식 PyPI에서 설치하며 pip_install.json에 실제 설치 버전·다운로드 해시를 기록한다. 수 GB를 다운로드하며 새 환경과 임시 설치에 15GiB 이상 여유 공간이 필요하다. 결과/임시 파일은 `~/pp_notes/aeb_gpu_prepare/gpu_*/`에 모은다. 출력된 AEB_GPU_LOG 경로에서 진행 중인 설치 로그를 볼 수 있다.

설치 뒤 새 Python에서 CUDA tensor, torchvision CUDA NMS, ROS cv_bridge와 기존 Object 필드, CARLA 클라이언트 버전을 검사한다. C3 모델은 1280×720 검은 영상 한 장으로 CUDA 웜업한다. `half=false`, conf 0.7을 사용한다. 정확도·주행 성능 시험은 아니다. 새 CUDA 환경에서 torch/torchvision이 실제로 로딩되는지 확인하고 CPU 환경의 배포 버전 목록, 기존 소스와 ROS 설치 보존을 대조한다.

정상 표시는 **AEB_GPU_ENV_READY**다. 새 index.html·summary.json·마지막 출력을 공유한다. 실패 시 AEB_GPU_ENV_FAIL과 실패 단계/로그 경로가 저장되며 새 환경은 남겨 둔다. 기존 환경을 지우거나 다시 만들지 않는다. 자동 재시도는 새 환경을 추가하므로 실패 후에는 보고서를 먼저 확인한다.

## 이후 범위

이 단계는 CARLA 서버를 설치하거나 실행하지 않는다. GPU 환경을 확인한 다음 CARLA 0.9.15 서버의 별도 설치·낮은 그래픽 설정 기동을 준비한다. 4GB VRAM에서 CARLA와 C3 동시 실행 여유는 아직 확인되지 않았다. GPU 웜업의 메모리 사용량은 서버와 함께 실제 측정할 때의 참고값이다. 전체 노드 소스/설치와 메시지 형식을 맞춘 뒤 S2 4.5m/conf 0.7/0.1배속 AEB 재시험으로 이어간다.

클라우드에는 해당 GPU가 없으므로 실제 CUDA 성공은 사용자 노트북에서 검사한다. 클라우드에서는 공식 휠 URL/해시, 드라이버·보고서·설치 위치 거부 조건, 새 환경 설치 실패 시 기존 환경 보존, CPU 환경의 CUDA 성공 거부를 검증했다.

[설치기 검증 기록](results/aeb_gpu_environment_preparation_2026-11-09.json): 보고서 선택·드라이버·설치 위치·실패 후 보존·CPU 성공 거부 등 9개 확인. 실제 CUDA 웜업 성공은 아직 사용자 결과 수신 전이다.

사용자 CUDA 환경 성공 결과 수신: CUDA tensor/NMS·C3·ROS·CARLA 클라이언트가 통과했고 기존 CPU 환경·소스·ROS 설치는 보존됐다. [확인 기록](results/aeb_gpu_environment_user_report_2026-11-09.json). [서버 설치·동시 GPU 점검](carla_server_smoke_notes.md)은 후순위로 보관하고, 최신 PR 요청의 Supervisor 일시 응답 누락 시험을 먼저 진행한다.
