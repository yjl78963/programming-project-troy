# S2 양보 해제와 S7 로컬 검증

코어·계획 86개, 단계 평가8개, 수집 회귀18개 및 실제 ROS 연결3건 통과. ROS에는 합성 객체·센서·ego 속도를 공급했고 CARLA 주행을 실행하지 않았다.

- validation.json: 최종 소스 해시와 검사 범위.
- ros_final.json: 두 아이 재출발/재제동, 동시 ID 유지, 센서 고장 latch 유지.
- planning_tests.log, sequence_tests.log, capture_tests.log: 검사 로그.

공식 S7의 실제속도1m/s 트리거는 보존했다. 별도0.2m/s trial의 최종 채택·실주행은 별도 확인한다. S3 완료 판정은 사용자 요청으로 보류했다.
