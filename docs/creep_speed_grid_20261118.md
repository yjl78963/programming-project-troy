# 크리프 속도 실험 준비

`occlusion_creep:=true occlusion_creep_speed:=1.5`로 명시적으로 속도를 선택한다. 허용 범위는 0..3m/s이다. 기존 기본값은 크리프 꺼짐이며, 켰을 때 속도 기본값은 1m/s이다. 실험 격자는 1/1.5/2/3m/s이다. 고속 설정은 실제 차량 안전 검증을 통과한 운용값이 아니다.

예: 동일 control/seed와 검토된 scenario에서 다음 인수를 `bash scripts/run_presentation_trial.sh`에 전달한다.

```text
mode:=carla p0_trial:=true response_grace:=true integration_recovery:=true
occlusion_creep:=true occlusion_creep_speed:=1.5 occlusion_preview:=true
occlusion_envelope_tolerance:=true realtime:=true realtime_rate:=0.1
```

2/3/4.5m 출발 YAML별로 네 속도를 독립 실행하고 충돌0·전면 범퍼 여유2m 이상·학교구역 제한·기한/누락·완주·통과시간을 비교한다. 원본 시나리오·입력·control/decision SHA와 설정을 실행마다 저장한다. 검토된 횡오프셋0.5m 및 lateral_gap 일치도 필요하다. 충돌0인 최고값보다 한 단계 낮은 값의 채택은 실제 측정 이후 결정한다. 현재 2/3m YAML, 오프셋 자료, 가림 없는 S3 기준시간 및 CARLA 폐루프 결과는 없다. 반응시간1s는 변경하지 않았다.

검증: `test_occlusion*.py` 52건, `test_envelope_tolerance.py` 14건, `test_creep_speed_grid.py` 2건을 통과했다. `scripts/check_creep_speed_grid_ros.py`의 실제 ROS 노드 28건과 launch 구성5건에서 상한 초과·보행자·미수신·경로 점유·센서 이상·실행 중 변경 거절을 확인했다. 데이터는 명시적 합성 입력이며 주행 성능 검증이 아니다. 최초 ROS 검사 실패는 기존 `ready()` 헬퍼의 목표8m/s 단정이 미리보기 설정과 충돌한 테스트 문제였고, 미리보기 전 준비3틱으로 수정한 후 통과했다.
