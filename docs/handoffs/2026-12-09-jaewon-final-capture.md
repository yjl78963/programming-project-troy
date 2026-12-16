# 김재원 최종 CARLA 통합 환경 확인 및 원본 수집 요청

수신: 김재원 / 요청: 이용재 / 작성: 2026년 12월 9일

12월 17일 결산 발표를 위해 12월 16일까지 필수 시나리오 수행과 최종 자료를 마무리하려고 합니다. 이용재 컴퓨터에서는 CARLA 주행을 실행할 수 없어, 연구실 PC의 CARLA 환경 확보·최신 통합 버전 적용·첫 실행을 부탁드립니다. 이용재는 수집·평가 도구 보완과 전달받은 원본의 분석을 담당합니다.

우선 환경 확인과 S3 첫 실행 결과를 12월 10일까지 공유해 주시면 이후 수정과 전체 시험을 이어갈 수 있습니다. 최종 시험 자료 확보 목표는 12월 14일, 리허설 및 최종 마감은 12월 16일입니다.

## 전달하는 버전

- 전달 파일: troy-final-capture-20261209.tar.gz 및 같은 이름의 .sha256.
- Git 기준 HEAD: 726d065903ed53784b4b62f7d2924f071dd297cd.
- 브랜치: feat/yongjae-final-validation-20261130. GitHub에 게시된 브랜치가 아니라 첨부 bundle 안의 로컬 브랜치입니다.
- 이번 수집·평가 변경은 bundle 위에 적용하는 working-tree.patch와 overlay에 들어 있습니다. HEAD만 비교하면 이번 변경 포함 여부를 알 수 없으므로 source_files.sha256으로 확인해 주세요.
- 11월 28일 Fusion 배치 최적화, S3 미리보기·허용 오차, 제어 taper 연결과 새로운 계측 도구가 포함됩니다. 실제 주행으로 검증된 최종 배포판은 아직 아닙니다.
- 제어 기준은 ef5a29c7d65f34c6b2ca56e3decba2bac043d9ed를 대조한 기존 11월 30일 작업본입니다. 현재 연구실 작업과 버전이 다르면 변경 내용을 먼저 공유해 주세요. 기존 연구실 폴더를 덮어쓰거나 강제 초기화할 필요는 없습니다.

## 1 환경과 별도 작업본 준비

기존 CARLA 0.9.15 서버·GPU·C3 모델·ROS 2 Humble 환경을 사용해 주세요. 새 작업본에서 빌드하고, 같은 RPC 서버를 사용하는 다른 시뮬레이션은 실행하지 않는 상태에서 시작합니다.

아래 예시는 ~/Downloads에 전달 파일을 받은 경우입니다. 새 폴더가 이미 있으면 다른 이름을 사용해 주세요.

~~~bash
cd ~/Downloads
sha256sum -c troy-final-capture-20261209.tar.gz.sha256
mkdir ~/troy-final-handoff-20261209
tar -xzf troy-final-capture-20261209.tar.gz -C ~/troy-final-handoff-20261209
git clone --branch feat/yongjae-final-validation-20261130 \
  ~/troy-final-handoff-20261209/source.bundle ~/troy-final-run-20261209
cd ~/troy-final-run-20261209
git apply --check ~/troy-final-handoff-20261209/working-tree.patch
git apply ~/troy-final-handoff-20261209/working-tree.patch
cp -a ~/troy-final-handoff-20261209/overlay/. .
sha256sum -c ~/troy-final-handoff-20261209/source_files.sha256
source /opt/ros/humble/setup.bash
~~~

연구실에서 사용하던 ROS와 CUDA를 함께 지원하는 Python 환경을 활성화한 뒤 다음을 실행해 주세요. 시스템 Python으로 임의 교체하거나 모델을 자동 다운로드하는 절차는 없습니다.

~~~bash
python -c 'import rclpy, yaml, numpy, cv2, torch; print(torch.cuda.is_available())'
colcon build --symlink-install --base-paths src --event-handlers console_cohesion+
source install/setup.bash
PYTHONDONTWRITEBYTECODE=1 python -B scripts/test_final_carla_capture.py
~~~

다음 항목을 먼저 회신 부탁드립니다.

- GPU/드라이버, Python 실행 경로, CARLA 서버 버전·실제 설치 경로.
- C3 모델 파일 ~/pp_models/carla_c3_v1.pt의 SHA256.
- 빌드 결과, 위 도구 검사 결과, 연구실 기존 소스와 이번 전달본 사이에 맞춰야 할 변경.
- RPC 127.0.0.1:2000 사용 가능 여부와 별도 ROS_DOMAIN_ID 97 사용 가능 여부.

## 2 S3 첫 실행

서버를 시작한 뒤 실제 설치 경로를 TROY_CARLA_ROOT에 넣어 주세요. --plan은 실행할 인수를 출력하며 CARLA나 파일 생성을 실행하지 않습니다.

~~~bash
export TROY_CARLA_ROOT=/실제/CARLA_0.9.15
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
python -B scripts/run_final_carla_validation.py \
  --case s3_latest --carla-root "$TROY_CARLA_ROOT" \
  --output ~/pp_final_runs/s3_latest_01 --plan

python -B scripts/run_final_carla_validation.py \
  --case s3_latest --carla-root "$TROY_CARLA_ROOT" \
  --output ~/pp_final_runs/s3_latest_01 --video
~~~

기본은 C3/conf 0.7/half=false/크리프 1m/s/0.1배속 락스텝입니다. half나 속도·도로 폭을 바꾸는 시험은 별도 출력 폴더로 기록해 주세요. 0.1배속 결과를 전체 20Hz 실시간 달성으로 보고하지 않습니다.

수집기는 자신이 시작한 launch와 recorder만 정리하며 CARLA 서버를 시작하거나 종료하지 않습니다. 브리지는 기존 동작대로 실행 종료 시 자신이 만든 actor와 world 설정을 정리합니다. 도구의 종료 코드 0도 시나리오 통과 판정은 아닙니다.

우선 확인할 항목은 다음과 같습니다.

- capture.json의 parameters_verified=true, bridge_evaluation.jsonl 생성, evaluation/summary.json 생성.
- 브리지의 실제 ego 역할명 ego_vehicle, 실제 C3 모델·제어 taper·미리보기·허용 오차 적용.
- launch.log/record.log의 오류와 제어 명령 timeout, bag·계측 틱 누락 여부.
- S3 접근 구간의 STOPPING_ENVELOPE_EXCEEDED emergency 유무, 실제 감속, 크리프 정지 반복, route_finished.
- 오류가 나면 원본 폴더를 그대로 공유해 주세요. 통과한 값으로 바꾸거나 불완전한 기록을 삭제할 필요는 없습니다.

## 3 환경 확인 뒤 실행할 비교와 필수 시나리오

첫 실행의 버전·계측이 정상인지 함께 확인한 뒤 다음 순서로 진행하면 됩니다.

1. s3_baseline과 s3_latest: 같은 장면·시드·모델에서 기존 정책과 미리보기+허용 오차+taper 비교.
2. s2_45, s2_8, s2_14: 제안 방식의 충돌·실제 전면 여유·정지 이후 접촉·재출발 확인.
3. 같은 S2 조건을 --method aeb 및 --method fixed_slow로 별도 실행해 비교.
4. 양보 해제 보완 후 s7: 첫 아이 횡단, 실제 재출발, 두 번째 아이 trigger, 재제동을 모두 확인.
5. S1·R1·R2는 검토된 연구실 시나리오를 --case custom --scenario 절대경로로 전달. R1/R2 차로 폭 등은 기존 합의값과 YAML에 맞게 --lane-width/--left-lanes/--right-lanes로 명시.
6. s5_night, s5_rain, s5_night_rain, s6_van, s6_bus, f1을 최종 같은 버전으로 실행.

s3_baseline은 과거 가림 정책 비교이며, “가림 없는 통과시간 기준 주행”이 아닙니다. S3 +20% 평가에는 같은 시작·끝 구간을 가진 가림 없는 기준 YAML과 별도 실제 주행도 부탁드립니다.

추가로 김재원 쪽에서 필요한 자료는 2m·3m 보행자 출발 YAML, 검토된 0.5m 횡오프셋 설정, 변경 후 실제 lateral_gap, S1 경로 끝 문제의 점군·TF·후보 형상입니다. 준비되지 않은 조건은 임의로 통과 처리하지 않고 목록을 알려 주세요.

## 4 공유할 자료

실행별 출력 폴더 전체를 pp_share/pp_runs 아래에 올려 주세요. 용량이 크면 압축해도 되며 bag 일부 토픽이나 파일만 선택해서 빼지 말아 주세요.

| 파일 | 용도 |
|---|---|
| capture.json, scenario.yaml | 실행 ID·버전·소스/모델/시나리오 해시·실제 명령 |
| 노드명.yaml | 실제 적용 파라미터: carla_bridge, yolo_detector, zone_manager, supervisor, risk_evaluator(제안 방식) |
| bridge_evaluation.jsonl | 같은 CARLA 틱의 실제 ego/보행자 바운딩박스, 차량 물리·날씨·단조시계 구간 |
| bag 폴더 전체 | 원본 영상·LiDAR·TF·지도·검출·객체·판단·제어·고장·이벤트 |
| evaluation/ticks.csv, events.json, summary.json | 틱별 결과·충돌/완주/고장·미확인 항목 |
| evaluation/camera.mp4, camera.frames.json | 원본 카메라 시각에 대응한 영상. 카메라 누락은 표시용 검은 프레임으로 구분 |
| launch.log, record.log, ros_logs | 실패 원인과 recorder 종료 확인 |

주행 후 ~/pp_final_runs의 해당 실행 폴더를 대상으로 sha256sum 목록도 함께 보관해 주세요. 충돌 없음은 CARLA collision sensor와 로그 완전성까지 확인하며, 거리 계산만으로 판정하지 않습니다.

## 5 완료 기준과 역할

이번 1순위 요청의 완료 기준은 연구실 환경 확보, 전달본 빌드·검사, 실제 파라미터와 계측 확인, S3 첫 실행 원본 폴더 공유입니다. 전체 S1/S2/S3/S5/S6/S7/F1 통과는 그다음 공동 검증 단계입니다.

이용재는 원본 분석, 거리·처리시간 평가, 판단·수집 도구 수정과 회귀 검증을 맡습니다. 김재원은 CARLA 실행 환경, 시나리오·제어·모델 적용, 실제 실행과 원본 공유를 부탁드립니다. 보행자 일반 양보 해제와 MRM/MRC latch 해제는 구분하며, latch를 자동으로 풀어 시연을 통과시키지 않습니다.
