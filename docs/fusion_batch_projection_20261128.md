# Fusion 배치 변환·투영

검출 있는 프레임의 점별 변환을 배치 처리하고 실제 원본627틱으로 비교했다. 전체 Fusion 활성 콜백 p95 237.617→37.748ms,50ms 초과88→0틱. 검출 있는88틱 p95 255.124→41.577ms. 39개 CSV 필드/627행 차이0, TTC 이후429틱 AEB 응답 누락·중복0, 정지 후418틱 hold 유지.

[변경·검증·실제 명령·입력·한계](../results/fusion_batch_projection_20261128/README.md), [정확한 wall/CPU 비교](../results/fusion_batch_projection_20261128/comparison.json), [최종 검증·해시](../results/fusion_batch_projection_20261128/validation.json).

기준 c611edc. NumPy 배치 연산의 연산 순서·math.hypot·중복/경계를 유지하고, 비-float/Transform 하위 클래스/NumPy 미설치/Python3.12 이후는 scalar를 사용한다. pp_tracking 빌드·단위98건·기존1000장면·추가1000회전장면·ROS29건 통과. 전체 파이프라인20Hz/연구실40ms/CARLA 성능은 별도다. 다음은 P05 같은 실행의 geometry/clock 및 P02 검토된 scenario/CARLA 자료 연결이며 필요한 자료는 결과 README에 명시한다. 로컬 커밋만 수행한다.
