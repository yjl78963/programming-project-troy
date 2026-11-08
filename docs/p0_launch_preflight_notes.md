# D47 P0 launch 연결과 실행 환경 사전 점검

D46 사용자 노트북 7/7 PASS 뒤, 검증한 P0 모듈을 독립 실행 launch에서 선택하고 실제 입력 환경의 차이를 확인하는 단계다. 다음 사용자 실행은 **읽기 전용 사전 점검**이다. 노드 시작·bag 재생·모델 로딩·추론·CUDA 실행·기존 설정 변경을 하지 않는다.

## 준비한 실행 연결

`src/pp_bringup/launch/p0_core_trial.launch.py`는 `supervisor_startup_trial`, `risk_context_trial`, HealthMonitor, ZoneInfoManager를 Python 모듈로 명시적으로 선택한다. 별도 entrypoint나 setup.py 변경 없이 선택한 Python을 사용한다. 가상환경 Python의 심볼릭 링크를 시스템 Python으로 치환하지 않는다. 차로 폭 3.5m·left_lanes=1·proposed·use_sim_time=true가 기본이며 값 검사를 한다.

클라우드에서 이 launch로 실제 네 프로세스를 띄웠다. 각 판단 토픽의 단일 발행자, trial 파라미터, 합성 입력 3틱 정지 대기와 다음 tick 정상 출력을 확인하고 종료했다. 실제 C3/bag/CARLA 실행은 아니다.

이 launch는 판단 노드 그룹이다. 검출/Fusion/입력 재생을 포함한 전체 bag launch는 아직 연결하지 않았다. 기존 integ.launch는 같은 네 종류 노드를 포함하므로 두 launch를 그대로 동시에 실행하면 중복 발행자가 생긴다. 이후 전체 통합은 기존 판단 그룹을 대체하는 방식으로 별도 연결해야 한다. 기존 launch는 수정하지 않았다.

## 이번 사용자 실행

```bash
cd ~/programming-project-troy
bash scripts/run_p0_launch_preflight.sh
```

새 검증 커밋의 설치기로 추가 파일을 먼저 설치한다. 기존 주석 차이 해시 허용과 부모 소스 보존은 유지한다. 기본 Python은 `~/pp_venvs/detector_cpu/bin/python`이며 P0_PYTHON으로 지정할 수 있다.

기본 bag은 D44 원본에 기록된 `~/pp_bags/20261103_S2_d25m_vp2_seed1`, 모델은 `~/pp_models/carla_c3_v1.pt`다. 위치가 다르면 다음처럼 명시한다.

```bash
bash scripts/run_p0_launch_preflight.sh --bag /절대/경로/bag --model /절대/경로/carla_c3_v1.pt
```

D46의 최신 7개 PASS summary와 현재 14개 소스 SHA가 같은지, 선택될 모듈과 실제 import된 소스가 같은지 확인한다. 설치 패키지, 컴파일된 메시지 필드, bag metadata의 필수 토픽·저장 파일 존재, 모델 SHA와 현재 검출 설정을 보고한다. MCAP 프레임이나 모델 내용을 실행하지 않는다. 패키지 버전은 설치 메타데이터로만 읽으며 다른 버전이라는 사실을 호환/비호환 확정으로 바꾸지 않는다.

완료 표시는 `P0_INTEGRATION_PREFLIGHT_COMPLETE`다. `CORE_TRIAL_READY=True`는 판단 그룹의 준비 조건을 뜻한다. `pending`은 모델·입력·추가 패키지 등 후속 확인 항목이며 전체 통합 실행 성공이 아니다. `blocked`가 있는 필수 점검은 core_trial_ready=false로 기록한다. 준비되지 않은 자원도 오류 없이 보고서에 보존한다.

출력은 `~/pp_notes/day47/p0_launch_preflight_*/index.html`, summary.json과 LOG_FILE이다. 두 파일과 마지막 출력을 받아 노트북 상태에 맞는 전체 bag 연결·C3 로딩 검증을 준비한다. 지면/발 가시성·velocity_unknown·부분 객체/양보 해제 제안은 기존처럼 미수락·미적용이며 메시지/운용 정책을 자동으로 바꾸지 않는다.

## 노트북 결과 확인 후

D47 사용자 HTML·summary와 점검 소스 3개를 대조했다. core_trial_ready=true, D46 소스 연결 14개·모듈·메시지·bag 파일/토픽은 통과했다. C3 경로 미존재, 기존 YOLO11n/conf 0.25·CUDA/FP16 설정, pp_integration 미설치가 남았다. [사용자 기록](results/day47_p0_launch_user_report.json)을 보존했고 [D48 CPU 샘플 검사](c3_cpu_sample_notes.md)를 다음으로 준비했다. 원본 설정을 바꾸거나 pp_integration을 자동 병합하지 않는다.
