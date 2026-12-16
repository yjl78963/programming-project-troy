# D10-2: MCAP 읽기 환경 준비

노트북에는 YAML만 있고 MCAP 데이터 파일은 아직 없다고 사용자가 확인했다.
`metadata.yaml`은 파일·토픽 목록이며 메시지 본문은 `.mcap`에 있다.
파일 확장자를 바꾸거나 빈 MCAP을 만들어 실제 녹화본을 대체하지 않는다.

## 지금 실행 가능한 준비 검사

ROS 2 Humble의 `ros-humble-rosbag2-storage-mcap`이 필요하다.
기존 작업 공간의 `install/setup.bash`와 `pp_msgs`를 사용한다.

```bash
cd ~/programming-project-troy
bash scripts/check_mcap_reader.sh --self-check
```

`MCAP_READER_SELF_CHECK_PASS`는 합성 MCAP 왕복 읽기·Actor 추가 필드·
중복 틱·GT 시간 불일치·clock 역행·YAML-only 거부를 확인한다.
팀원 녹화본 수신, 전체 센서 점검, 센서 정확도, 알고리즘 성능을 뜻하지 않는다.
결과와 로그는 `~/pp_notes/day10`에 저장하며 검사마다 새 폴더를 만든다.

## 원본 파일을 받은 뒤

우선순위는 `20261103_S2_d25m_vp2_seed1`이다. 해당 폴더에
`metadata.yaml`, `meta.yaml`, `20261103_S2_d25m_vp2_seed1_0.mcap`을 함께 둔다.

```bash
bash scripts/check_mcap_reader.sh --bag "$HOME/pp_bags/20261103_S2_d25m_vp2_seed1"
```

명시한 폴더만 읽는다. YAML에 나열된 실제 파일이 없으면
`BAG_DATA_NOT_RECEIVED`와 종료 코드 2를 반환한다.
성공 시 `MCAP_SAMPLE_READ_PASS`는 Ego/Clock/GT/SimEvent 네 토픽의
역직렬화·연속 틱·시각 대응만 확인한다. 센서 전체 점검은 별도다.
스캔 상한은 선택된 메시지 10,000개이며 상한에 걸리면 통과하지 않는다.
원본 metadata와 MCAP의 SHA256을 전후 비교하여 변경을 확인한다.

이 세 녹화본은 S2의 서로 다른 입력 조건이고 README상 일정 속도 스텁 주행이다.
제안 방식/AEB/고정 서행의 비교 실험으로 대입하지 않는다.
검출 출력은 녹화본에 없으므로 이후 모델을 실행하고 GT와 시각을 맞춰 평가해야 한다.
GT는 평가 전용이며 제어 입력으로 사용하지 않는다.
