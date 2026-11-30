# 이용재 최종 발표 준비 — 2026-11-30 중단 체크포인트

최종 발표: **2026-12-17**. 사용자 `$troy-work 중단 후 커밋` 요청으로 신규 구현과 장시간 시험을 중단했다. **실제 CARLA 실행 0회**이며 S3·S2·S7 통과 또는 실패를 판정할 측정값은 없다. 이번 커밋은 미완성 실행 준비 WIP다. Push·PR 게시·병합은 하지 않았다.

## 작업 위치와 보존

- 작업 경로: `/home/jaey/programming-project-troy-final-20261130`
- 브랜치: `feat/yongjae-final-validation-20261130`
- 부모 HEAD: `419b3cc4ffa2a0f4a2f4e6718e2c634d417f77c3` (11/28 Fusion 최적화 체크포인트).
- 체크포인트 SHA: `git log -1 --format=%H -- docs/progress/yongjae.md`로 확인한다.
- 기존 closeout worktree는 clean을 유지했다. `programming-project-troy-reclone-20261117`의 미커밋 세 파일(`check_presentation_ros.py`, `prepare_isolated_integration.py`, `presentation_baseline.json`)과 기존 원본 작업본을 보존했다. 보존 상태와 diff 해시는 `results/final_validation_20261130/checkpoint.json`에 있다.

## 확인과 완료한 준비

현재 원격을 `git ls-remote`로 확인했다. control `ef5a29c7d65f34c6b2ca56e3decba2bac043d9ed`, 이용재 원격 `d3037b5121fcc2ad847603a21c8b3d414bd20d95`로 로컬 추적 정보와 일치했다. `origin/feat/jaewon-control:docs/commit_map_20261116.md`와 소스를 대조했다. 예전 c322bd0→b9975a4, 13c625d→dddc7a4, cb15635→e4673b7이다.

최신 체크포인트는 A `occlusion_preview`(c616273)와 B `occlusion_envelope_tolerance`(af6710e)를 이미 포함한다. 김재원의 taper는 기존 실행 bridge에는 없어서 별도 worktree에 현재 control SHA의 bridge·detector·제공자·S2 4.5/8/14m·S3·S7 시나리오를 가져왔다. 기존 보호 integ.launch/context/risk_ctx/fusion_ctx는 현재 control의 원본 바이트다. `s2.launch.py`와 `presentation_trial.launch.py`에는 `cap_guard_taper`와 `carla_pythonapi` 선택을 추가했으며 실제 파라미터 적용은 아직 검증하지 않았다. 기본 taper는 0.0을 유지한다.

Gmail 프로젝트 알림을 조회하고 [PR #3](https://github.com/yjl78963/programming-project-troy/pull/3)의 전체 코멘트와 리뷰를 확인했다. 최신 팀 요청의 실제 작성자는 `kkjjww62`, [S3 요청](https://github.com/yjl78963/programming-project-troy/pull/3#issuecomment-6916006715)이다. 마지막 코멘트는 이용재의 B 결과 보고이며 새 팀 요청을 발견하지 못했다. 정식 리뷰는 0개다. Gmail 첫 8건의 검색 결과를 읽었고 더 오래된 알림 페이지는 이번에 추가 조회하지 않았다.

Drive `gdrive:pp_share`와 `pp_runs`를 지정된 config/shared-with-me로 조회했다. 최신 관련 파일은 `integ/closed_s3_prop_taper.csv`(108882B, 11/16 21:03:56 KST), 원본 `integ/share_20261111_replay.tar`(4748974080B), CSV archive(1146363B)다. 새 S3/S2/S7 주행 자료는 목록에서 발견하지 못했다. 과거 bag 재생 결과를 실제 새 CARLA 결과로 사용하지 않는다.

## 환경 확보와 중단 상태

호스트 읽기 검사에서 GTX1650Ti/4096MiB/driver580.178.04가 정상이다. 샌드박스 안의 nvidia-smi 실패는 실제 호스트 GPU 부재가 아니었다. CARLA 서버 설치·프로세스·RPC2000 포트는 없었다. 공식 패키지 HEAD는 HTTP200, 8386636048B, Accept-Ranges bytes를 반환했다.

기존 검증 설치기를 사용했다. 과거 참조 bc99becc→현재 fb0bead0의 GPU preparer 바이트 SHA256은 모두 `43659de777ba38b58057bae2b659a7686eb2a3266559b2384d8055ebe23e9811`로 같았고, 설치기 자체도 해당 참조 SHA 변경 외에는 바이트가 동일함을 확인했다. 기존 저장소를 수정하지 않고 `/home/jaey/pp_notes/final_validation_20261130/prepare_carla_server_verified_legacy.py`에 보관했다.

1. 필수 libomp5 부재로 사전 점검 실패.
2. 시스템 설치 시도는 sudo 비밀번호 필요로 실패(패키지 변경 없음).
3. 공식 Ubuntu libomp5/libomp5-14 deb를 작업 전용 경로에 추출하고 libomp.so 링크를 생성했다. `LD_LIBRARY_PATH`와 `LIBRARY_PATH`로 사용하면 런타임 검사를 통과했다.
4. 설치기 Python urllib 다운로드는 HTTP403으로 실패했다.
5. curl 다운로드는 진행됐으나 사용자 중단으로 PID11235에 SIGINT, exit130. 부분 파일 **6501986304B**를 보존했고 세션 작업 프로세스는 남지 않았다. 서버는 아직 시작하지 않았다.

원본 실패 보고서와 runtime log는 `results/final_validation_20261130/`에 복사했다. 다운로드 파일·deb·빌드·인증정보는 Git에서 제외했다.

## 검증 결과와 미완성 부분

- 새 worktree `colcon build --symlink-install --base-paths src --event-handlers console_cohesion+`: **8패키지 성공, 37.3초**. Python 패키지 실행 shebang은 GPU venv Python을 사용한다. 원본 빌드 로그: `log/latest_build/`.
- `scripts/run_final_carla_validation.py`의 `py_compile` 통과. tracked diff 공백 검사 통과.
- 새 ROS·launch 회귀 및 실제 live parameter dump: **미실행**.
- S3 접근 envelope emergency, 감속, 크리프 반복, 가림·스쿨존 시간, 제한속도, route_finished: **측정값 없음**.
- S2 4.5/8/14m 충돌·중심거리·범퍼 외곽 여유·정지 이후 접촉: **측정값 없음**.
- S7 첫 보행자 후 재출발·두 번째 재제동: **미실행**. 양보 해제 코드 변경 없음. MRM/MRC latch 변경 없음.

새 수집기는 원본 bag·live parameters·RPC 평가 형상·물리·날씨를 저장하고 자신이 시작한 stack/recorder만 정리하도록 초안 작성했다. **실행 전 반드시 수정할 알려진 문제:**

- RPC ego 역할을 `'ego'`로 찾지만 현재 bridge는 `'ego_vehicle'`를 사용한다. 그대로면 물리 캡처 검증이 실패한다.
- Python `-c` ros2cli wrapper에서 `main()` 반환 코드를 `SystemExit`로 전파해야 한다.
- ticks CSV·이벤트 평가·실제 범퍼와 보행자 외곽의 형상 거리 계산·영상 exporter는 아직 없다. 수집기 manifest의 경로는 예정 경로이며 실제 산출물이 아니다.
- 통합 source의 live parameter 적용, scenario/seed/날씨/차량 물리/제어 조건 일치, 충돌 센서와 정지 후 이벤트 관찰을 확인해야 한다.

기존 유효한 Fusion 원본 627프레임/39필드 동등성 및 로컬 성능 결과는 변경 영향이 없으면 재사용한다. 이번 작업은 Fusion 논리를 수정하지 않았다. 모든 검증은 원본 체크포인트 범위를 넘겨 해석하지 않는다.

## 재개 첫 명령과 순서

```bash
curl --fail --location --retry 2 --continue-at - --max-time 1200 --output /home/jaey/pp_notes/final_validation_20261130/CARLA_0.9.15.tar.gz https://downloads.carlasim.com/Linux/CARLA_0.9.15.tar.gz
```

완전 다운로드 크기와 gzip CRC를 확인한 뒤, 다음으로 서버 설치·Town02+C3 GPU smoke를 수행한다. 로컬 런타임과 GPU 보고서를 유지한다.

```bash
cd /home/jaey/programming-project-troy
export LD_LIBRARY_PATH=/home/jaey/pp_notes/final_validation_20261130/runtime_libs/extracted/usr/lib/llvm-14/lib:${LD_LIBRARY_PATH:-}
export LIBRARY_PATH=/home/jaey/pp_notes/final_validation_20261130/runtime_libs/extracted/usr/lib/llvm-14/lib:${LIBRARY_PATH:-}
/usr/bin/python3 -B /home/jaey/pp_notes/final_validation_20261130/prepare_carla_server_verified_legacy.py --gpu-report-sha256 8310ea7c79a79363e92684793dd20039a0679434689d6d363b58da17225b2d10 --archive /home/jaey/pp_notes/final_validation_20261130/CARLA_0.9.15.tar.gz
```

설치기는 smoke 후 자신이 시작한 서버를 종료하므로 실제 주행 전에 생성된 `start_server_low.sh`와 Town10 로딩을 확인한다. 수집기와 평가기를 완성하고 관련 회귀를 통과한 뒤 기능 단위 커밋을 남긴다. 실제 주행 시:

```bash
cd /home/jaey/programming-project-troy-final-20261130
source /opt/ros/humble/setup.bash
source install/setup.bash
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
# 아직 실행 금지: 위 수집기 미완성 항목부터 수정·검증해야 한다.
/home/jaey/pp_venvs/detector_gpu_aeb_5pcikvjt/bin/python scripts/run_final_carla_validation.py --case s3_baseline --output /home/jaey/pp_notes/final_validation_20261130/s3_baseline_01 --carla-root <설치된_package_경로>
```

순서는 S3 baseline/latest(같은 C3/conf0.7/half=false/seed1/realtime0.1/1m/s, A+B+taper만 비교 선택) → 실패 분석·영향 시험 재실행 → S2 4.5/8/14m → 선행 통과 뒤 양보·재관측 정책과 S7이다. GT는 평가 전용으로만 쓴다. MRM/MRC는 일반 양보 정지와 구분하고 운영자 리셋 없이 자동 해제하지 않는다. 최종 커밋·push·PR 정책은 **로컬 커밋만**이다.
