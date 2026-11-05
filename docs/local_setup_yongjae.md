# 이용재 노트북 — 첫날 실행 기록과 재현 방법

계획상 D1은 2026-11-04(한국 시간)이다. 날짜는 기존 실행계획 기준이며 실제 명령 실행 시각은 원본 로그가 제공되면 보완한다.

사용자가 첫날 4번 정상 완료 확인까지 성공했다고 보고했다. 노트북의 원본 성공 로그를 이 저장소로 전달받은 것은 아니다. 선택 빌드·메시지 왕복 성공은 사용자 확인으로 기록하고, 아래 코드의 클라우드 재검증은 별도 기록한다.

## 현재 범위

- Ubuntu 22.04·ROS 2 설치: 사용자 제공 정보. Humble 환경 적용 명령을 사용했다.
- 시스템 Python의 정확한 버전, 노트북 Git SHA, GPU 사양: 미수집.
- 오늘 확인 대상: `pp_msgs`, `pp_bridge` 선택 빌드와 임시 제어 노드의 메시지 왕복.
- 미검증: 노트북 전체 4개 패키지 빌드, CARLA, YOLO, 실제 차량 제어, 센서 융합·위험 판단·MRM.
- 클라우드 소스 기준: `4b6ca85`. 이 값이 노트북 SHA와 같다고 가정하지 않는다.

## 새 터미널에서 준비

노트북 경로:

```bash
source /opt/ros/humble/setup.bash
cd ~/programming-project-troy
source install/setup.bash
export ROS_DOMAIN_ID=73
export ROS_LOCALHOST_ONLY=1
```

클라우드 경로는 `/workspace/programming-project-troy`다. 클라우드에는 ROS가 호스트가 아닌 기존 `troy-dev` 컨테이너에 있으므로 그 안에서 ROS 명령을 사용한다. 노트북으로 `build/`, `install/`, `log/`를 복사하지 않는다.

## 빌드가 필요할 때

이미 성공한 빌드를 매번 지울 필요는 없다. 소스/의존성이 바뀔 때 저장소 루트에서 실행한다. 실패하면 `source` 단계로 넘어가지 않는다.

```bash
set -o pipefail
colcon build --symlink-install --packages-up-to pp_bridge --parallel-workers 2
```

위 명령이 성공한 뒤:

```bash
source install/setup.bash
ros2 interface show pp_msgs/msg/EgoState
ros2 interface show pp_msgs/msg/TargetSpeed
```

## 첫날 발생한 오류

스크린샷에 다음 오류가 있었다.

```text
failed to create symbolic link .../build/pp_msgs/ament_cmake_python/pp_msgs/pp_msgs
because existing path cannot be removed: Is a directory
```

심볼릭 링크를 만들 위치에 기존 일반 디렉터리가 있어 실패한 것이다. 이전 빌드 옵션이 달랐을 가능성은 있으나 정확한 생성 경위는 미확인이다. 기존 `build/`, `install/`을 홈 폴더의 별도 백업 위치로 이동한 뒤 재빌드하는 해결 방법을 안내했다. 이후 사용자가 성공했다고 보고했다. 사용자가 실제로 수행한 백업 경로·명령 원문은 별도로 수집하지 않았다.

이 오류가 다시 없으면 정리 작업을 반복하지 않는다. `src/`를 삭제하거나 불필요하게 `sudo colcon build`를 사용하지 않는다. 백업 복사본의 오래된 `setup.bash`를 적용하지 않는다.

## 수동 통신 시험

각 터미널에 준비 명령을 적용한다. 터미널 A:

```bash
ros2 run pp_bridge stub_supervisor --ros-args -p speed:=5.0
```

터미널 B:

```bash
ros2 topic echo /control/target_speed --once
```

터미널 C:

```bash
ros2 topic pub --rate 2 /ego/state pp_msgs/msg/EgoState \
  "{header: {frame_id: map}, tick: 42}"
```

정상 출력 조건은 `tick=42`, `frame_id=map`, `speed=5.0`, `emergency=false`, `source=stub`다. 이 값은 재현 기준이며 사용자의 원본 출력을 옮겨 적은 것이 아니다. A의 속도를 3.0으로 바꾸어 반복하면 출력도 3.0이어야 한다. 시험 후 A/C에서 Ctrl+C로 종료한다.

## 자동 통신 시험 — 새로 추가한 코드

이 스크립트가 임시 supervisor와 시험 노드를 직접 만들고 종료한다. 수동 시험 노드·입력 발행기는 모두 종료하고 실행한다. 이 파일이 노트북 소스에 전달된 후에만 사용할 수 있다.

노트북 저장소 루트에서:

```bash
mkdir -p ~/pp_notes/2026-11-04
python3 scripts/check_stub_roundtrip.py --speed 5.0 \
  --report ~/pp_notes/2026-11-04/roundtrip_5.json
python3 scripts/check_stub_roundtrip.py --speed 3.0 \
  --report ~/pp_notes/2026-11-04/roundtrip_3.json
```

틱 42·43·44마다 헤더, 설정 속도, 긴급 여부, 출처를 확인한다. 통과하면 각 틱에 `PASS`가 출력되고 종료 코드가 0이다. 틀린 응답·시간 초과·보고서 저장 실패는 0이 아닌 종료 코드다. 기존 JSON은 덮어쓰지 않으므로 재시험은 새 파일명을 쓴다.

`--expected-speed`는 실패 검증용이다. `--speed 5.0 --expected-speed 6.0`은 의도적으로 실패해야 한다. 이 결과를 정상 통신 실패와 혼동하지 않는다. 이 시험은 합성 입력의 ROS 왕복만 검증하며 실제 자율주행·안전성·주행 지연 시험이 아니다.

추가한 스크립트는 클라우드 ROS 환경에서 5.0·3.0 각각 3개 틱 통과, 5.0/기대값 6.0 불일치 실패 감지를 직접 확인했다. 증거는 `docs/results/day1_cloud_verification.json`에 있다. 사용자의 노트북에서도 새 스크립트가 실행됐다고 주장하는 기록은 아니다.

## 추가로 남길 환경 정보

노트북에서 실행해 실제 값을 작업 일지에 보완한다.

```bash
lsb_release -ds
echo "$ROS_DISTRO"
/usr/bin/python3 --version
git rev-parse HEAD
git status --short
```

원본 빌드 로그·위 자동 시험 JSON은 `~/pp_notes/`에 보존하고, 대용량 데이터나 자격 증명은 커밋하지 않는다.
