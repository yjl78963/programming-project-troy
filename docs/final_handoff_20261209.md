# 트로이 최종 통합 전달 — 이용재 → 김재원 (2026-12-09)

이 압축 파일 하나를 사용합니다. 이전 개별 S1/S2/S7·수집기 전달본을 추가 적용하지 않습니다. 이 문서가 현재 설치·검증·수집 절차의 기준입니다. source.bundle, working-tree.patch, overlay는 한 소스를 복원하는 구성 요소이며 과거 압축 파일 여러 개를 합친 묶음이 아닙니다.

2026-12-09 V2 최종 소스입니다. 이전 동일 이름의 V1도 이 파일로 교체합니다. 이용재 쪽 주행 전 구현·실험 기준 결정을 완료한 전달본입니다. CARLA 폐루프 성공, 최신 완주·충돌 회피·전체 인지+판단50ms는 실제 실행 확인 전입니다. 김재원 PC에서 수집한 뒤 이용재가 분석합니다. 팀원에게 자동 발송하지 않았습니다.

## 1. 새 폴더에 설치

전제: 연구실 Ubuntu/ROS Humble/CARLA/C3 환경, colcon·C 컴파일러·python3-dev. 기존 작업 폴더에는 덮어쓰지 않습니다. 아래 폴더가 있으면 새 이름을 사용합니다.

~~~bash
mkdir "$HOME/troy-final-package-20261209"
tar -xzf "$HOME/Downloads/troy-final-20261209.tar.gz" -C "$HOME/troy-final-package-20261209"
cd "$HOME/troy-final-package-20261209"
/usr/bin/python3 -B INSTALL.py --workspace "$HOME/troy-final-workspace-20261209" --build
cd "$HOME/troy-final-workspace-20261209"
source /opt/ros/humble/setup.bash
source install/setup.bash
export PYTHONDONTWRITEBYTECODE=1
~~~

설치기는 로컬 Git bundle에서 새 폴더를 만들고 patch·overlay를 적용한 뒤 소스 SHA256을 확인합니다. 네트워크 fetch·push·기존 작업본 수정은 하지 않습니다. C 확장은 대상 PC에서 빌드하고 다른 PC의 .so를 복사하지 않습니다. 확장 소스 해시가 다르면 NumPy로 돌아가며 최종 수집기는 실행을 거부합니다. 빌드 성공과 native_verified를 먼저 확인합니다.

C3 모델은 기존 "$HOME/pp_models/carla_c3_v1.pt"를 사용하며 압축에 중복 포함하지 않습니다. 최종 수집기는 src/pp_bringup/config/final_validation_runtime.json의 SHA256과 대조합니다. 고정 모델 SHA256: ef2e6fe4712e7d8cf3b3f1d1a02fc4f1e477845d972452670aecbb89aed98c41.

## 2. CARLA 없이 설치·기능 검사

~~~bash
/usr/bin/python3 -B scripts/run_final_local_checks.py \
  --output "$HOME/pp_final_runs/local_checks_01"
~~~

소스·네이티브 투영·계획/추적/안전·평가 코어·직렬화 bag·S1/S3/양보 분석과 합성 ROS 연결을 검사합니다. 실제 차량 운동·검출기 정확도·시나리오 성공 시험은 아닙니다. validation.json과 로그를 보관합니다.

## 3. 필수16조건 수집 준비

CARLA 서버는 기존 연구실 환경에서 구동합니다. S5 밤/비에는 서버 -quality-level=Epic을 사용합니다. 수집기가 Epic을 RPC로 확인했다고 표시하지 않습니다.

~~~bash
export CARLA_ROOT=/실제/CARLA/설치경로
/usr/bin/python3 -B scripts/run_final_matrix.py prepare \
  --suite smoke --seeds 1 --output "$HOME/pp_final_runs/smoke_01"
~~~

prepare는 실행표·동결 시나리오·소스 해시만 만들고 CARLA를 시작하지 않습니다.

| 조건 | 개수 | 확인 |
|---|---:|---|
| S1 R2 | 1 | 학교 진입 전 감속·이탈 후 가속·경로 끝 정지 |
| S2 R3 | 3 | 출현거리4.5/8/14m·양보·재출발·여유 |
| S3 R3/R1/R2 | 3 | 보행자 없는 가림의 정지·통과 시간 |
| S7 final_restart_0p2 | 1 | 첫 양보 후 두 번째 출현·재제동·재출발 |
| F1 | 1 | 카메라 중단→Health/MRM/제동/실제 정지 |
| S5 | 3 | 밤/비/밤+비 |
| S6 | 2 | 승합차/버스·자차 안쪽 차로 |
| S2 R1/R2 | 2 | 좁은 구간·가림 후보·정지 |
| 합계 | 16 | 제안 방식·seed1 |

R1/R2는 폭4m, S6는 left_lanes0/right_lanes1입니다. 생성 시나리오는 원본을 보존한 별도 파일이며 기본 날씨가 없던 조건에는 같은 clear 값을 명시합니다. 최종 S7은 s7_consecutive_final_restart.yaml(final_restart_0p2)을 선택합니다. 첫 보행자 통과 뒤 실제 재출발 속도0.2m/s 이상, 양의 전면 거리·가림 진입·3틱 안정 조건을 모두 요구합니다. 실제 크리프 약0.76m/s에서 두 번째 출현을 검증하기 위한 명시적인 최종 조건 변경입니다. 기존 s7_consecutive.yaml의1m/s 조건은 원본 바이트 그대로 보존하며 별도 회귀 조건으로 남깁니다. 이 선택은 이용재 전달본의 운용 결정이고 팀 합의 완료를 뜻하지 않습니다. 두 actor가 실제 출현하지 않으면 성공이 아닙니다.

## 4. 같은 실행표로 수집

먼저 S3와 S2 8m를 확인한 뒤 나머지를 이어갑니다.

~~~bash
/usr/bin/python3 -B scripts/run_final_matrix.py run \
  --batch "$HOME/pp_final_runs/smoke_01" --carla-root "$CARLA_ROOT" --only s3_latest
/usr/bin/python3 -B scripts/run_final_matrix.py run \
  --batch "$HOME/pp_final_runs/smoke_01" --carla-root "$CARLA_ROOT" --only s2_8
/usr/bin/python3 -B scripts/run_final_matrix.py run \
  --batch "$HOME/pp_final_runs/smoke_01" --carla-root "$CARLA_ROOT" --resume
~~~

기본 realtime_rate0.1은 ROS 준비 시간을 확보하는 느린 실행입니다. 1배속 성능은 새 batch에서 --realtime-rate 1.0으로 따로 검사합니다. 같은 batch 중간의 배속·소스·시나리오 변경은 거부합니다. 오류가 나면 해당 실행에서 중단하고 로그를 확인합니다. 실패한 캡처는 덮어쓰지 않고 새 batch 이름을 사용합니다. --resume은 소스·시나리오·원본 bag·형상 기록이 일치하는 완료 캡처만 건너뜁니다.

수집기는 실제 노드 파라미터/C3를 확인하고 bag, capture.json, scenario.yaml, bridge_evaluation.jsonl, 원본 시각 영상·로그를 저장합니다. GT 형상·가시성은 평가에만 쓰고 판단 입력에 넣지 않습니다.

## 5. 비교·반복·격자

~~~bash
/usr/bin/python3 -B scripts/run_final_matrix.py prepare \
  --suite comparison --seeds 1 --output "$HOME/pp_final_runs/comparison_01"
/usr/bin/python3 -B scripts/run_final_matrix.py run \
  --batch "$HOME/pp_final_runs/comparison_01" --carla-root "$CARLA_ROOT"
~~~

comparison은 같은16조건 × 제안/AEB/고정서행 =48회/seed입니다. --seeds 1 2 또는 --repetitions 2로 반복을 준비합니다. 횟수와 소요량을 batch.json에서 확인합니다.

grid는 출현거리4.5/8/14m × 보행속도1/2/3m/s × 초기 진입속도4.17/6/8.33m/s =27조건, 보행자 없는 진입속도3조건을 합쳐30조건 ×3방식=90회/seed입니다. prepare --suite grid로 만듭니다. 브리지가 시작 시 실제 차량 속도를 설정하고 scenario_start 첫 기록이 요청값 ±max(0.15m/s,5%) 안에 있어야 유효 비교입니다. 구역 상한은8.33m/s로 공통 설정합니다. 보행자 출현 틱 실제 속도는 별도 기록합니다.

크리프 선택 실험은 prepare --suite creep로 만듭니다. 거리2/3/4.5m × 크리프 상한1/1.5/2/3m/s의12조건, 같은 상한의 보행자 없는 S3 4조건, 가림 없는 S3 기준1조건 =17조건 ×3방식=51회/seed입니다. 횡오프셋은 왼쪽0.5m이며 지도/센서 간격과 Risk 좌표에 같은 오프셋을 적용합니다. 상한은 실제 주행속도 보장이 아니므로 실측을 확인합니다.

실험 전 고정 판단 기준은 scripts/final_experiment_policy.py입니다. 반응시간1초·가정 제동4m/s²·정지여유2m의 정지거리 모델을 표시하지만 물리 보정 완료값이 아닙니다. 정지거리 부족을 충돌 불가피로 바꾸지 않습니다. 불가피 제외 목록은 빈 목록으로 고정하여 관측 충돌을 모두 결과에 남기고 사후 제외하지 않습니다.

## 6. 결과 통합 분석

~~~bash
/usr/bin/python3 -B scripts/run_final_matrix.py review \
  --batch "$HOME/pp_final_runs/comparison_01" --output "$HOME/pp_final_runs/comparison_review_01"
/usr/bin/python3 -B scripts/plot_final_review.py \
  --batch "$HOME/pp_final_runs/comparison_01" --output "$HOME/pp_final_runs/comparison_plots_01"
~~~

smoke에도 같은 review 명령을 씁니다. 미실행은 not_run, 변조·다른 실행은 invalid, 기록이 있어도 recorded_requires_review입니다. 자동 시나리오 합격은 생성하지 않습니다.

- S1: 학교 속도·재가속·차단/UNKNOWN·후보/경로 끝 거리.
- S2/S5/S6/S7: 실제 양보 결정·긍정 관측1초 해제·실제 재출발·S7 두 번의 서로 다른 actor trigger. actor ID와 perception track ID는 별개입니다.
- S3: 접근/크리프의 정지·emergency·감속·통과 시간. 실제 물리·날씨·서버·모델·노드 조건·소스·시나리오/seed가 같은 완료 실행만 AEB 대비+20%를 계산합니다.
- F1: 주입·Health 고장·MRM·제동 명령·측정 감속·0.5초 유지 정지를 분리합니다. 이미 감속/정지 중인 주입으로 반응 성능을 입증하지 않습니다.
- 재현율: 같은 틱 GT 가시성·검출·형상 영수증이 모두 있어야 집계합니다. person IoU≥0.5·confidence≥0.7·visible_pixels≥40·30m 이내 기준입니다. 누락은 빈 검출과 구분합니다.
- 관측→제동: 나중에 위험 보행자가 된 track의 첫 유효 관측과 새 양의 brake 명령을 연결합니다. 기존 제동·근거 누락은 미확인입니다.
- 계획 감속: 실제 Zone 접근 감속으로 식별한 표본만 모으며 전체 최대 감속과 구분합니다.

잠정 목표: 학교 경계30km/h, 계획 감속3m/s², 회피 가능 조건 충돌0, 정지 전면 여유2m, S3 AEB 대비 시간+20%, 재현율90%, 관측→제동2틱, 인지+판단50ms, F1 감속 시작0.5초입니다. 충족 여부는 실제 자료로 판정합니다.

수집기는 같은 프로세스의 monotonic으로 두 구간을 구분합니다. 전체 브리지 주기는 world.tick 반환→센서 대기→제어 적용입니다. 인지+판단은 현재 센서 발행 직전→같은 틱 명령 수신 직후이며 DDS·직렬화·추론·융합·판단·Supervisor 응답을 포함합니다. 현재 카메라/LiDAR 입력과 같은 틱 명령이 모두 확인된 프레임에만 값을 냅니다. 누락 프레임이 있으면 전체50ms 충족 판정을 보류합니다. 둘 다 순수 CPU 시간이 아닙니다. LiDAR 계산·스레드 CPU·발행 지연은 별도로 기록합니다. 최신 전체 파이프라인20Hz는 연구실 확인이 필요합니다.

## 7. 최종 활성 기능과 로컬 검증 범위

- D: 정상 입력5연속 틱 뒤 누락 예산을 복구합니다. Supervisor MRM 해제는 운영자 reset 조건을 유지합니다.
- E1/E2: 크리프와 센서 기반 양의 가시성 검사를 함께 사용합니다. 후보 뒤의 격자를 통과하는 실제 LiDAR ray가5연속 프레임 모두 확인돼야 cleared입니다. 빈 점군·미수신·계산 지연·희소 ray·창 안 점·지원 밖 곡률은 해제하지 않습니다. 이전 결과를 재사용하면 cleared=false로 내보냅니다. 가림 해제만으로 보행자 양보 기억을 풀지 않습니다.
- E2의 기하 가정: 평지, 최소 보행자 반경0.3m, 격자0.25m, ray 허용오차0.05m, 후보 뒤0.5~2.5m, 높이0.3~1.8m. 만능 가시성 증명이 아니므로 실제 센서·장면 적합성은 연구실에서 확인합니다.
- B: 반대편 이탈을 긍정적으로 관측한1초를 요구하고 단순 미검출·timeout으로 양보를 풀지 않습니다.
- C: 최종 AEB는 bounded swept입니다. 작은 yaw/tilt는 기존 직선 식을 사용하고 곡선·자세는 full quaternion과 시간 구간 보수 여유로 검사합니다. yaw rate≤0.5rad/s, tilt≤0.15rad 범위를 넘으면 미확인 보호를 적용합니다.
- G: LiDAR 후보 확정·후면 복구·gap·실제 횡오프셋과 지도 비교≤1m 보고를 포함합니다. ID 숫자 일치 대신 형상을 비교합니다.
- Object 메시지 타입은 유지합니다. 미확정 객체는 confidence=0,num_points=0 센티널로 전달하며 속도0을 정지 객체로 인정하지 않습니다. 센서 best effort, 제어 reliable/keep-last5, 같은 호스트 SHM 설정을 사용합니다.

원본 S3 830프레임의50ms 간격 ROS 재생에서 계산 최대48.764ms·p9528.373ms, 발행 최대28.268ms, 프레임 누락0을 확인했습니다. 네이티브 ray 검사와 Python switch interval1ms를 사용한 해당 자료·호스트의 결과입니다. 전체 인지·판단 및 새 차량 궤적 성공은 이 결과로 주장하지 않습니다. 기능·평가 검사574건과 합성 ROS 연결34건을 통과했습니다. 정확한 수치와 소스 해시는 results/final_closeout_v2_20261209에 보관합니다. 원래 요청과 구현/검증의 연결은 docs/final_scope_closure_20261209.md를 참고합니다.

## 8. 회신 자료·발표 확정

사용한 batch 전체와 review/plots, 서버 조건·품질 설정을 한 결과 묶음으로 보관합니다. raw bag·메타·소스/모델 해시·형상·판단 진단·영상·충돌·노드 파라미터·오류 로그를 제외하지 않습니다.

이용재가 소스/시드/물리/시각을 대조하고 실패·누락을 포함한 결과표·그래프·시연 영상을 확정합니다. 실제 S1 원인/S7 트리거/최신 S3 목표와 충돌·여유 판정은 이 단계에서 마무리합니다. 12월16일 마감·17일 발표 준비 기준이며 과거 결과나 로컬 합성 PASS를 최신 실주행 성공으로 바꾸어 쓰지 않습니다.
