# 현재 노트북의 CARLA 설치 준비 정보 수집

사용자 업로드에서 별도 폴더 통합 합성 검사 48개 PASS를 확인했다. [상위 보고서 검증 기록](results/isolated_integration_user_report_2026-11-09.json). CARLA 설치 상태에 대한 답변은 **설치 안 됨 또는 잘 모름**이다. 다음은 실제 주행 전에 현재 노트북의 설치 위치·GPU·드라이버·메모리·디스크·Python SDK를 확인하는 단계다.

`collect_aeb_runtime_context.py`를 고정 배포 커밋에서 새 /tmp 파일로 꺼내 실행한다. `--prior-summary`에는 방금 통과한 `isolated_3agosd6h/summary.json`을 지정한다. 기존 48개 검사를 재실행하지 않는다.

수집기는 다음을 수행한다.

1. 로컬에 있는 하위 보고서 3개의 해시와 AEB 13/yaw 9/후속 ROS 4개 결과, 로직 14+8개 합계, 검사 소스 해시와 원본 전후 스냅샷 일치를 대조한다.
2. GPU/드라이버(lspci·nvidia-smi가 있으면), RAM과 결과 저장 파일시스템의 여유 공간을 기록한다.
3. 홈·Downloads·/opt의 CARLA 이름 폴더에서 CarlaUE4.sh와 PythonAPI/carla를 확인한다. 전체 디스크 검색이 아니므로 미발견을 설치 부재로 단정하지 않는다. 아는 경로가 있으면 `--carla-root`로 지정한다.
4. 기존 detector_cpu 가상환경에서 PyTorch·Ultralytics·NumPy 배포 버전, CUDA 사용 가능 여부, CARLA SDK와 ROS Object 필드를 읽는다. C3 가중치 존재/해시를 기록하며 추론은 실행하지 않는다.
5. CARLA SDK가 이미 있으면 localhost:2000에서 클라이언트/서버 버전만 조회한다. world/tick/차량 생성·제어는 호출하지 않는다.
6. 수집 전후 원본 파일 해시와 Git 상태가 같은지 확인한다.

기본 결과 경로는 `~/pp_notes/aeb_runtime_context/context_*/`이고 **AEB_RUNTIME_CONTEXT_COMPLETE**가 수집 완료 표시다. 이것은 CARLA 설치·서버 실행·실제 AEB 시험 준비 완료 표시가 아니다. SDK/GPU가 없거나 Python 탐색에 실패한 정보도 보고서에 기록된다. 기존 통과 자료가 바뀌었거나 원본 보존 검사에 실패하면 AEB_RUNTIME_CONTEXT_FAIL로 중단한다.

새 index.html·summary.json·마지막 출력을 공유하면 노트북의 CARLA 설치 가능 조건과 Python/그래픽 드라이버 호환성을 확인해 다음 설치·전체 소스 빌드 경로를 정한다. 수집기에서 소프트웨어를 설치하거나 기존 ROS 메시지/소스를 변경하지 않는다.

실제 재시험 카드는 계속 S2 4.5m/conf 0.7/0.1배속, max_yaw_rate=0.05/max_tilt=0.02를 유지한다. 현재 별도 합성 폴더를 바로 전체 CARLA 실행 폴더로 사용하는 단계는 아니다.

검증: [수집기 클라우드 기록](results/aeb_runtime_context_cloud_verified_2026-11-09.json). SDK만 있고 서버가 없는 환경 및 SDK가 없는 Python 환경의 정상 수집, 하위 보고서/소스/스냅샷 변경 거부 5개를 확인했다. 사용자 노트북의 실제 GPU·설치 결과와 구분한다.

사용자 결과 수신 완료: GTX 1650 Ti 4GB/드라이버 580.178.04, RAM 31.12GiB, 여유 141.06GiB, CPU 전용 PyTorch와 CARLA SDK 미설치를 확인했다. 다음은 [별도 CUDA 환경 준비](aeb_gpu_environment_notes.md)다.
