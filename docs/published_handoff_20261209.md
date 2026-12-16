# 2026-12-09 최종 전달본 게시

사용자 요청에 따라 이용재의 오늘 변경과 검증 기록을 최종 검증 브랜치에 커밋하고 공유 드라이브에 최종 파일 하나를 업로드한다. GitHub 브랜치는 feat/yongjae-final-validation-20261130이다.

- [최종 통합 전달 파일](https://drive.google.com/file/d/1IKK0dBv8Ne_3rJ9ZgwEdrebgUfMJBHu9/view?usp=drivesdk)
- 공유 위치: pp_share/troy-final-20261209.tar.gz
- 크기: 6,198,813 bytes
- SHA256: 7eb3f9bdece24516f425847bc706412f1e8b63226f8597591fbc0c88880ce60a
- Drive readback: 부모 pp_share, shared=true, 크기·SHA256 로컬 파일과 일치
- 설치/실행: 압축 안 README.md 또는 [최종 절차](final_handoff_20261209.md)
- 원래 요청별 구현/주행 전 결정: [범위 종료 기록](final_scope_closure_20261209.md)

## 검증 근거

새 작업공간 복원 소스1,184개 해시 일치, 8패키지 빌드, 기능·평가574검사, 합성 ROS34경우 통과.
원본 S3 830프레임50ms 간격 재생에서 계산 최대48.76319ms, 발행 최대28.26734ms; 프레임 누락0.
smoke16/comparison48/grid90/creep51의 실행표 명령 구성을 확인했다.
상세 결과는 results/final_closeout_v2_20261209/release_summary.json 및 release_checks/validation.json이다.
패키지별 새 설치 검증 원본은 /home/jaey/pp_notes/final_closeout_v2_20261209/package_verification/verification.json에 보존한다.

CARLA 실주행은 이번에 실행하지 않았다. 실제 시나리오·충돌·여유·전체50ms, S7 두 번째 출현과 S1/S3 물리 검증은 김재원이 수집한 뒤 이용재가 분석·수정·발표 자료로 확정한다.

## 아카이브와 커밋의 관계

공유 아카이브는 baseline726d065의 bundle+patch+overlay로 오늘 검증한 소스 전체를 복원한다. GitHub에는 동일 구현·검증 파일을 한 최종 커밋으로 기록하고 이 게시 안내·진행 기록을 추가했다.
게시 안내를 쓰기 위해 이미 검증된 아카이브를 다시 만들지 않았으므로 다운로드 파일의 해시는 동일하다.
이전 개별 전달본을 추가 적용하지 않으며 이 파일 하나를 사용한다. 기존 PR3은 closed 상태여서 해당 브랜치를 덮어쓰지 않고 최종 검증 브랜치를 게시한다. 공유 권한을 변경하거나 팀 메시지를 보내지 않는다.
