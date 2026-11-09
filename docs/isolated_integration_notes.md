# 현재 노트북 별도 폴더 통합 검사

[최신 저장소 요청 반영](plans/2026-11-09-repository-update.md): 실제 AEB 출발 때의 yaw 순간값 문제를 위한 직선 평가 프로필과 ROS 9개를 추가했다. 이전 39개 묶음에 이어 총 48개를 확인한다.

다음 단계는 같은 노트북에서 AEB·양보 해제·Fusion 범위 제외를 함께 확인하는 것이다. 기존 노트북 AEB 13/13 PASS를 유지하고, 별도 PC 없이 누락된 통합 제공자를 검사 폴더에 준비한다.

## 실행

기존 통합/브리지/시험 노드를 종료한다. 검증한 40자리 배포 커밋을 fetch하고 그 커밋의 `scripts/prepare_isolated_integration.py`를 `/tmp`의 새 임시 파일로 꺼내 실행한다. 대화에서 제공한 고정 커밋 명령을 사용한다.

준비기의 기본값은 다음과 같다.

| 항목 | 기본값 |
|---|---|
| 현재 저장소 | 명령을 실행한 `~/programming-project-troy` |
| 결과·별도 소스 | `~/pp_notes/isolated_integration/isolated_*/` |
| ROS 설치 | `/opt/ros/humble/setup.bash` 및 현재 저장소의 `install/setup.bash` |
| 시험 Python | `~/pp_venvs/detector_cpu/bin/python` |
| 통합 제공자 | control `f0494ebe590428d60d75705ca570b2e7653aedd4` |
| ROS 통신 | domain 89, localhost |

준비기 인자는 `<검증커밋> --source <현재저장소> --python <시험Python> --output-root <결과루트>`다. 처음 실행은 기본값으로 충분하다. 출력 폴더가 현재 저장소 안이면 생성 전에 거부한다. 재실행은 매번 새 폴더를 만든다.

## 구성과 확인

1. 기존 저장소의 파일 해시·Git HEAD/상태를 저장한다. 추적 파일과 src/scripts/docs/scenarios의 비무시 미추적 파일을 포함한다.
2. 별도 Git 저장소에 배포 커밋을 checkout한다. 현재 저장소는 checkout/merge하지 않는다.
3. 고정 control의 pp_integration 패키지 전체와 integ.launch.py를 별도 폴더에만 추가하고 부모 소스 해시를 검사한다. control 객체가 로컬에 없으면 별도 저장소에서 GitHub의 해당 커밋을 fetch한다.
4. 기존 ROS 설치를 읽고 별도 폴더의 Python 소스를 먼저 로딩한다. 메시지나 기존 설치를 재빌드하지 않는다.
5. AEB ROS 13개 → 직선 yaw 설정 ROS 9개 → 양보 14·범위 8개 로직 → 후속 ROS 4개를 검사한다(총 48개).
6. 기존 소스·Git 상태와 검사 소스 보존을 대조한다.

통과 표시는 **`ISOLATED_INTEGRATION_CHECK_PASS`**다. 최상위 `index.html`, `summary.json`, 마지막 터미널 출력을 공유한다. summary에는 소스 커밋, control 추가 파일 해시, 기존 설치 위치, `original_source_unchanged`, 하위 검사 결과가 기록된다. `original_before.json`/`original_after.json`과 setup/checks 로그도 같은 폴더에 남는다.

실패하면 새 결과 폴더의 summary와 해당 로그를 보존한다. 기존 D44 Fusion을 교체하거나 기준 해시를 바꿔 통과시키지 않는다. 기존 ROS 설치/가상환경이 없으면 준비 단계에서 중단한다.

## 이후 범위

사용자 노트북의 48개 PASS 상위 결과를 수신해 검증했다. CARLA 설치 여부가 불확실하므로 [환경 정보 수집](aeb_runtime_context_notes.md)을 먼저 실행한다.

이 준비기는 합성 ROS 검사용 소스 구성을 제공한다. CARLA·C3 추론·실제 주행을 실행하지 않으며, 전체 control 브랜치 병합이나 모든 노드의 별도 빌드도 수행하지 않는다. 이 폴더를 그대로 실제 차량 launch에 사용하는 단계는 아직 아니다.

사용자 결과가 통과하면 기존에 성공한 CARLA 전체 명령과 bridge/controller/모델/설치 상태를 대조해 실제 AEB 출발·아이 앞 정지를 먼저 준비한다. 그다음 conf 0.6의 실제 배경 박스와 S7 양보 해제·재출발을 확인한다. 기존 성공 명령의 시나리오·seed·controller·conf·half·realtime 조건을 유지한다.

클라우드 검증: [노트북 재현 환경 결과](results/isolated_integration_cloud_verified.json). 사용자 노트북 실행 및 실제 CARLA 결과와 구분한다.
