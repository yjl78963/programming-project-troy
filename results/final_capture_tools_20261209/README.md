# 최종 수집 도구 검증 2026년 12월 9일

실제 CARLA 실행은 하지 않았다. 김재원이 실행할 수집·평가 도구의 로컬 검증 결과다.

- validation.json: 18개 도구 검사, 변경 Python 7파일 구문 확인과 소스 SHA256.
- tests.log: 실제 ROS 직렬화 SQLite fixture와 MP4 재생 검사, 회전/오프셋을 가진 전면 face, 같은 실행/시각 대조, 자료 누락·완주 누락·종료 코드·파라미터 검사의 로그.
- original_bag_extraction.json: 기존 11월 11일 S2 AEB 원본627틱과 카메라627프레임 추출. 원본 해시 불변이며 기존 충돌4424·마지막 목표속도 미기록4838을 보존한다. 새 판단이나 새 차량 움직임의 결과가 아니다.

원본에 없는 실제 ego 형상·전체 처리 구간은 UNKNOWN으로 남긴다. 생성한 원본 카메라 MP4는 대용량 산출물이므로 저장소에 넣지 않고 /home/jaey/pp_notes/final_capture_tools_20261209/에 보관한다.

실제 실행과 전달 방법: ../../docs/handoffs/2026-12-09-jaewon-final-capture.md.
