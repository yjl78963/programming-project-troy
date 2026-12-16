# D49 C3 전체 프레임 검출 bag 생성

D48 사용자 결과에서 검토한 C3 해시, CPU/FP32·conf 0.6, 원본 294개 영상/Ego와 샘플 3장 정렬을 확인했다. tick 20139에서 person 1개(score 약 0.8522)를 검출했고 세 샘플 추론은 약 135–155ms였다. 표본 3장으로 전체 처리량을 보장하지 않으며 50ms 이내 실시간 통합 성공으로 해석하지 않는다.

다음은 같은 원본 **294개 영상 전체**를 오프라인 추론해 나중에 공급할 검출 전용 MCAP으로 저장하는 단계다. pp_integration을 설치하거나 기존 launch/메시지/모델/설정을 바꾸지 않는다. D48에서 이미 배치한 C3를 재사용하며 모델 재다운로드나 패키지 업그레이드는 없다.

## 실행

새 검증 커밋 설치 뒤 실행한다.

```bash
cd ~/programming-project-troy
bash scripts/run_c3_detection_cache.sh
```

기본 bag은 `~/pp_bags/20261103_S2_d25m_vp2_seed1`이다. 최신 D48 PASS summary를 자동 선택한다. 다른 기록은 `--bag /경로 --proof /경로/summary.json`으로 함께 지정한다. D48 뒤 원본 파일·설정·모델·검사기·런타임 버전이 바뀌었으면 중단하고 그 변경을 먼저 확인한다. 해시나 경로를 임의로 편집해 우회하지 않는다.

원본과 D48 증거를 해시로 확인한 뒤 전체 Ego를 색인하고 이미지가 tick/stamp 순서대로 모두 대응되는지 검사한다. 모든 영상에서 같은 C3·CPU·half=false·conf=0.6·기존 박스 필터를 사용한다. 진행 상황은 `C3_CACHE_PROGRESS=10/294`처럼 출력된다.

## 출력과 통과 조건

결과는 `~/pp_notes/day49/c3_detection_cache_*/`의 다음 파일이다.

- index.html, summary.json, frames.csv
- detections_bag/: `/perception/detections` **한 토픽만** 담는 MCAP과 metadata.yaml
- detections_bag/c3_cache_provenance.json: 모델·원본·D48 증거·파라미터·코드·출력 해시
- detection_c3_cpu_trial.yaml: 기존 설정을 보존한 별도 시험 설정

통과: `C3_DETECTION_CACHE_PASS`, status=passed, source_frames=processed_frames=detection_messages=readback_messages=294. 빈 검출도 한 메시지로 저장하며 추론 실패를 빈 결과로 바꾸지 않는다. 내보낸 MCAP의 raw payload SHA·원래 이미지 기록 timestamp·tick/stamp·프레임 순서·개수를 재확인한다. D48의 샘플 3장은 이미지 SHA와 검출 개수/좌표/점수를 다시 비교한다. 수치 비교 허용 오차는 점수 1e-4, 좌표 1e-3px다.

출력 MCAP에는 이미지/Ego/clock/GT를 복사하지 않는다. 원본과 결합해 사용할 때는 동일 stamp/tick과 출처 해시를 확인해야 하며, 서로 독립적인 bag player를 임의로 동시에 실행하는 절차는 아직 제공하지 않는다. 나중에 원본 센서 입력과 함께 연결할 파생 검출 입력이며 이번 실행은 ROS 노드나 bag play를 시작하지 않는다.

추론 시간은 YOLO.predict CPU 구간이며 bag IO·프로젝트 박스 필터·Fusion·Risk·제어를 제외한다. 원본 actor GT를 읽지 않으며 정확도/정밀도/재현율을 평가하지 않는다. 기존 YOLO11n/conf 0.25의 D11/D44 검출 지표나 일반 20Hz 성능과 합치지 않는다. 위치/속도/지면/발 근거와 양보 해제·velocity_unknown 제안은 이 캐시로 확정하지 않는다.

## 클라우드 검증 범위

검토한 실제 C3로 합성 MCAP 7개 전체를 추론하고 검출 전용 MCAP 7개를 다시 읽었다. 빈 검출 7개 보존과 D48 샘플 3개 일치, 원본 보존을 확인했다. 별도로 nonempty 검출 CDR 읽기, payload/timestamp/tick 변경·누락, D48 설정/소스/런타임 변경 거부 등 12개 검사를 통과했다. 사용자 원본 294개 전체 추론은 다음 사용자 실행이며 클라우드에서 대신 실행했다고 기록하지 않는다.

## 사용자 실행 확인 (2026-11-09 KST)

[업로드 결과 확인](results/day49_c3_detection_cache_user_report.json): 294개 전체 처리·저장·재읽기, 29프레임에서 31박스, 빈 검출 265개, D48 샘플 3개 일치다. 첨부 HTML은 정확히 일치하고 입력/모델/코드 해시 연결을 확인했다. 사용자 cache MCAP/CSV는 이번 업로드에 없어 클라우드에서 독립 재검사하지 않았다. 다음은 [D50 단일 재생 bag](c3_replay_bag_notes.md)에서 실제 캐시를 다시 읽고 원본과 결합하는 단계다.
