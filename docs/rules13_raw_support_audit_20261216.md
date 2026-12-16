# rules13 원본 투영·깊이 분석 도구

**원본 분석 도구 구현·합성 검증 완료. rules13 실제 원본 분석/새CARLA는 미실행이고 장기 정지 판정은 미해결 유지.** 이전 중단 시 제안만 했던 도구를 이번에 작성했다. 온라인 Fusion/Risk/Supervisor 코드와 파라미터는 변경하지 않았다.

## 무엇을 확인하는가

`scripts/audit_fusion_support_bag.py`는 원본 bag을 읽기 전용으로 두 번 순회해 지정 tick의 실제 RGB·CameraInfo·LiDAR·C3검출·ego·clock·TF를 대조한다. ROS 노드/제어 publisher를 만들지 않고 GT를 읽지 않는다. 기하 연산은 capture 당시와 바이트가 같은 기존 Fusion 코드를 사용한다.

- capture의 전체 bag SHA256과 실제 파일을 실행 전후 대조한다. 잘라낸 bag을 원본 전체 해시로 가장하지 않는다.
- capture HEAD의 `fusion_tracker.yaml` Git blob을 읽고 기록 해시와 대조한다. 현재 기하3파일도 capture의 해시와 같아야 한다.
- 입력 미수신·중복·다른 stamp/frame/tick·중복/과거ego 세션·잘못된TF/시계·충돌 TF/부모는 정상 관측으로 바꾸지 않는다.
- 현재 박스별 독점/공유점과 필터 후 전체 투영점을 CSV에 보존한다. 공유점은 깊이 지지에서 제외한다. 유효 점의 깊이 군집별 점수(개수)·최소/최대/중앙값/폭을 기록한다.
- DEPTH_SPREAD_TOO_LARGE, AMBIGUOUS_DEPTH, INSUFFICIENT_POINTS, LIDAR_DEPTH_DISAGREEMENT, TRUNCATED_BOX를 기존 연산과 구분해 기록한다.
- bbox/점수·실제 ego 자세와 extrinsic·내부행렬·평지 발광선 깊이·LiDAR 깊이와의 잔차를 함께 저장한다.
- `--images`는 원본 RGB를 PNG로 내장한 SVG에 박스와 투영점을 그린다. 청록=박스 독점점, 노랑=공유 제외점, 회색=박스 밖의 필터 통과점. 원본 픽셀을 재추론하거나 검출 confidence를 바꾸지 않는다.

한 번에 **1~16개 정확한 tick**을 고른다. 이 제한은 메모리 사용을 제한하는 오프라인 도구 예산이다. 시간/시나리오별 온라인 예외 규칙이 아니다. 출력은 새 폴더만 허용하며 원본 bag 안에 쓰지 않는다. 전체 bag 해시/순회 비용이 있으므로 실시간 지연 측정에 사용하지 않는다.

## 실행

ROS2 Humble과 해당 저장소 pp_msgs 빌드가 필요하다. GPU/C3 모델 재추론/CARLA 서버는 필요 없다. 저장소는 capture HEAD를 포함하는 Git 이력이 있어야 한다. 기존 [설치·빌드](lab_team_fix_20261215.md)와 [rules13 인수인계](rules13_followup_20261216.md)를 따른다. 기존 작업본을 덮어쓰지 말고 PR6 브랜치 별도 clone에서 실행한다.

원본과 capture는 연구실의 실제 경로로 지정한다. 아래 환경변수는 디렉터리 경로용이며 기본 시스템변수를 덮어쓰지 않는다.

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export PYTHONDONTWRITEBYTECODE=1
unset TROY_PIPELINE_TIMING_DIR
TROY_RULES13_ARCHIVE=/실제마운트/pp_archive/2026-12_bags/rules13_pr5b_20261216
TROY_RULES13_CAPTURE="$HOME/pp_final_runs/rules13_pr5b_20261216"
/usr/bin/python3 -B scripts/audit_fusion_support_bag.py \
  --bag "$TROY_RULES13_ARCHIVE/lap290_a/bag" \
  --capture "$TROY_RULES13_CAPTURE/lap290_a/capture.json" \
  --ticks 2292,2346,2372,2458,5161 \
  --feet-margin-px 2 --ground-z 0 --images \
  --output "$HOME/pp_final_runs/rules13_support_01/lap290_a"
```

같은 방식으로 case/ticks/output을 바꾼다. 아래는 저장 CSV에서 선택한 **미실행 계획**이다. 선택된 시각·원본 해시는 [계획 JSON](../results/rules13_20261216/support_audit/raw_sample_plan.json)에 있다.

| case | 대표 tick |
|---|---|
| lap290_a |2292,2346,2372,2458,5161|
| lap290_b |43518,43597,43598,44574,44832,46490|
| s2_norule |84596,84664,84676,85442|
| s2_rule |94266,94333,94346,94972|
| lap_kids |136060,136062,136071,136073,136077,136140,136214,136530|

박스 양상·첫/마지막 정지·주요 오류·빈 검출 전환을 대표하도록 골랐다. **이 표본만으로 추적 이력/소실/재진입/최종 held 해제의 전체 시퀀스를 검증하지 않는다.** 이전 보고의 연속 원본 요청 구간도 계속 필요하다.

결과 `summary.json`의 `status=audited`/exit0은 **요청 표본의 입력·분석 완료**일 뿐, 박스가 사람인지/위험이 없는지/주행이 성공했는지 뜻하지 않는다. `status=incomplete`/exit2는 해당 frame.error를 확인한다. 해시·세션·TF 충돌 같은 전체 전제 실패는 예외로 중단하며 summary가 만들어지지 않을 수 있다. 출력/디스크 오류를 센서 고장으로 기록하지 않는다.

## 해석과 적용 한계

실제 Fusion context ground/feet 파라미터가 capture에 완전히 덤프돼 있지 않다. 따라서 기본 `ground-z=0`, `feet-margin-px=2`는 **명시한 재구성 가정**이며 실제 측정/확정 runtime값이라고 부르지 않는다. 알고 있는 실제값이 다르면 값을 명시하고 별도 출력에 분석한다. depth 잔차는 오차 원인의 단서이며 센서 동기화 오차0이나 보행자 위치 범위의 인증이 아니다.

`POSITION_SUPPORTED_CONDITIONAL_MODEL`도 해당 평지/발 모델 아래 한 프레임의 위치 지지일 뿐이다. RangeLimited/Partial tracker·속도 신뢰도·Risk/rule_risk·Supervisor 전체를 재생하지 않는다. 현재 경로/보행자의 가능한 이동 범위 분리나 경로 밖 인증도 계산하지 않는다. 잘린 박스에 가상의 발 위치를 만들어 안전하다고 제외하지 않는다. 원본 Fusion 진단은 비교 자료로만 보존한다.

버스 표면/배경 오검출 여부는 생성 SVG의 RGB 박스와 해당 CSV 점/군집을 직접 대조한다. 점들이 실제 사람 표면인지 버스·배경인지, 자세와 TF가 맞는지 확인하기 전에는 온라인 제외 기준을 채택하지 않는다. 유효 객체 유지와 불확실 객체 보류의 기존 보호가 계속 우선이다.

대형 SVG/CSV/원본은 `pp_share/pp_runs/integ/rules13_followup_20261216/raw_support_<새batch>`에, 소형 분석 요약·모델 가정·해시·검증 경계는 저장소 결과 폴더에 보존한다. 현재 원본은 연구실 외장에 있어 이 호스트에서 실행하지 못했다.

## 실제 검증·재개

- 신규24검사 + 기존script74검사 = **98검사 PASS**. SQLite3/MCAP의 실제 ROS CDR 합성 센서 입력을 읽었다.
- 깊이폭/다중군집/깊이불일치/희소점/공유점/중복점·잘린박스·정상+불확실 다중박스·빈검출과 미수신 구분 검사.
- 센서중복/잘못된stamp·frame·ego중복·소스/설정/bag 해시 불일치·잘못된/상충TF·TF부모충돌·원본내 출력금지 검사.
- CLI를 합성MCAP에 실제 실행해 SVG/CSV/JSON 생성 확인. 합성 원본 해시 전후 동일. 실제 rules13 원본 분석0, 새CARLA0, 수정후50ms 미측정.
- 기존620검사 manifest의 모든 기존 소스 해시 동일 확인. 온라인 변경이 없어 빌드/기존36ROS/보류18+18 검사는 이전 유효 결과를 재사용했다. 이번98검사는 새로 실행한 수치다.

소형 [검증 영수증](../results/rules13_20261216/support_audit/validation.json)과 [합성 출력 예시](../results/rules13_20261216/support_audit/synthetic_example.json). 전체 로그·합성 bag/이미지는 `/home/jaey/pp_notes/rules13_20261216/support_audit_resume_01`에 보존했다. 이 자료를 실제 연구실 센서 결과로 세지 않는다.

재개 첫 작업은 연구실에서 위 명령으로 **실제 원본**을 분석해 RGB/점/깊이/자세를 대조하는 것이다. 원본을 새로 전달받으면 원본 해시를 확인하고 같은 도구를 실행한다. 근거가 확보될 때까지 버스/S2/보도아이 장기 정지는 미해결, main 통합 보류를 유지한다.

[전체 검증/합성 bag·출력·분석 도구 압축](https://drive.google.com/file/d/1MzvgRj107hBBtQ__2LKbmWq2klu3sWNn/view?usp=drivesdk)을 pp_share 후속 폴더에 업로드했다. 31640B, SHA256 `9ef5612355554efff138cb2d3b7145929bd63099dd029a099691f647c4fb05b2`, 원격 SHA256/MD5/크기 일치·shared=true readback 확인. 실제 rules13 원본을 담은 파일은 아니다.
