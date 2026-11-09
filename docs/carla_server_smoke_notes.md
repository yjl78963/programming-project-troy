# 현재 노트북 CARLA 서버 설치·동시 GPU 웜업 — 후순위 저장본

**발표 전 다음 실행은 이 서버 설치기가 아니다.** [최신 팀 실험 보고](https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6741816946)에 따라 Supervisor 응답 한 틱 누락의 영구 latch 완화 시험을 먼저 준비한다. 이 서버 설치기는 필요할 때 쓰도록 저장했다. [준비기 검증 기록](results/carla_server_preparation_2026-11-09.json).

사용자 GPU 환경 준비 결과는 정상 통과다. CUDA tensor/NMS, C3 검은 영상 웜업, ROS cv_bridge/Object와 CARLA 0.9.15 클라이언트를 확인했고 CPU/GPU 작업 환경과 기존 소스 보존이 기록됐다. [사용자 확인 기록](results/aeb_gpu_environment_user_report_2026-11-09.json). C3 웜업 중 예약 메모리는 192MiB, 전체 GPU 여유는 약 3414MiB였다. 288ms는 최초 웜업이며 프레임 처리량/20Hz 결과가 아니다.

다음은 서버를 별도 설치하고 작은 맵에서 C3와 함께 점검하는 단계다. 고정 배포의 prepare_carla_server.py를 /tmp 파일로 꺼내 실행하고 `--gpu-report-sha256`으로 방금 통과한 GPU 보고서를 지정한다. 기본적으로 ~/pp_notes/aeb_gpu_prepare/gpu_*/summary.json 중 해시가 일치하는 보고서를 찾는다.

## 설치·다운로드

- 공식 0.9.15 릴리스 본문의 Linux 주소 `https://downloads.carlasim.com/Linux/CARLA_0.9.15.tar.gz`를 사용한다. 대용량 다운로드·압축 해제이므로 시간이 걸린다. 새로 받을 때 압축 파일의 남은 용량과 추가 40GiB 여유 공간을 확인하고, 압축 해제 중에도 5GiB를 남긴다.
- 캐시는 ~/pp_notes/carla_server/cache다. 정상 다운로드는 SHA256을 로컬에 기록하고, 중단된 파일은 HTTP Range로 이어받는다. 이 SHA는 공개된 배포자 체크섬과 대조한 값이 아니라 받은 파일의 보존 기록이다. HTTPS와 gzip CRC/구조를 검사한다.
- 설치는 ~/pp_simulators/CARLA_0.9.15 아래 새 package_* 폴더에 수행한다. 기존 미등록 폴더는 덮어쓰지 않는다. 완료 설치 기록과 핵심 파일 해시가 맞으면 재시도 시 기존 설치를 사용한다.
- 이미 공식 패키지를 받아 두었다면 `--archive <CARLA_0.9.15.tar.gz>`로 로컬 파일을 읽을 수 있다. 원본 압축 파일은 변경하지 않는다.
- 경로 이탈·위험한 링크·특수 파일·손상된 압축은 실행 전에 거부한다. 서버는 일반 사용자로 실행하며 드라이버를 바꾸지 않는다. `--install-runtime-libs`를 지정하면 누락된 OpenMP/Vulkan 실행 라이브러리(libomp5·libvulkan1)만 sudo apt로 설치한다. 필요한 경우 터미널에서 sudo 암호를 요청한다.

## 실제 점검

기존 CARLA/실험 프로세스를 마친 뒤 실행한다. 2000/2001/2002 포트에 다른 서비스가 있으면 종료시키지 않고 중단한다.

설치한 서버를 Town02, Low, RenderOffScreen, 640×360, 무음과 20fps 설정으로 시작한다. Intel/NVIDIA 노트북에서 NVIDIA 오프로드 환경을 지정하고, nvidia-smi의 그래픽 프로세스가 직접 띄운 서버 그룹에 속하는지 확인한다. RPC에서 서버 버전 0.9.15와 Town02 맵을 읽어 확인한다. 차량 생성·제어·월드 설정 변경 RPC나 ROS 노드는 실행하지 않는다.

서버가 살아 있는 동안 검증한 GPU Python으로 같은 1280×720 검은 영상 C3 웜업을 수행한다. 렌더러와 CUDA GPU가 일치하고, 서버가 살아 있으며 웜업이 통과해야 성공이다. 끝나면 직접 시작한 서버 프로세스 그룹만 종료한다. 기존 CPU/GPU 배포 버전 목록과 소스/ROS 설치 보존도 대조한다.

정상 표시는 **CARLA_SERVER_SMOKE_PASS**다. 새 index.html·summary.json·마지막 출력을 공유한다. 설치 후 실패해도 완료 설치와 캐시가 남으므로 다시 전체 파일을 받을 필요는 없다. 실패 단계에 따라 carla_server.log, server_probe.log, concurrent_smoke.log를 함께 확인한다. Ctrl+C로 중단한 경우에도 자료와 중단 상태를 남기며 직접 띄운 서버를 정리한다.

결과 폴더에 start_server_low.sh를 저장한다. 직접 다시 실행할 때도 기존 포트 상태를 먼저 확인한다. 점검 종료 후 서버는 자동 종료된 상태다.

## 통과 범위

작은 Town02 맵과 검은 영상의 동시 GPU 점검이다. S2/Town10 실제 영상·차량 제동·전체 노드 폐루프·20Hz를 검증한 결과가 아니다. 실제 S2 환경은 더 많은 메모리를 사용할 수 있다. 통과 후에는 별도 전체 통합 작업본과 메시지 형식을 맞춰 S2 4.5m/conf 0.7/0.1배속, half=false, max_yaw_rate=0.05/max_tilt=0.02의 AEB 재시험을 준비한다.

클라우드에서는 실제 GPU/대형 서버를 실행하지 않았다. 공식 릴리스 URL을 확인하고 소형 압축/HTTP 응답 및 직접 만든 시험 프로세스로 재개·해제·보존·정리를 검증했다. 클라우드의 공식 다운로드 HEAD 요청은 프록시에서 거부되어 원격 서버 응답/용량을 확인하지 못했다. 노트북 실행기가 실제 다운로드와 서버를 검사한다.
