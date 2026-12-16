# 모델 가중치

두 모델 모두 Ultralytics YOLO11n(COCO 사전학습)을 CARLA에서 직접 모은 데이터로 미세조정했다. 실행 전 `~/pp_models/`에 복사한다.

```bash
mkdir -p ~/pp_models && cp models/carla_c3_v1.pt models/rule_v1.pt ~/pp_models/
sha256sum ~/pp_models/carla_c3_v1.pt ~/pp_models/rule_v1.pt
```

| 파일 | 용도 | 클래스 | SHA256 |
| --- | --- | --- | --- |
| `carla_c3_v1.pt` | 보행자 검출 (`yolo_detector`, 최종 수집기가 해시 확인) | COCO 80종 head, person만 사용 | `ef2e6fe4712e7d8cf3b3f1d1a02fc4f1e477845d972452670aecbb89aed98c41` |
| `rule_v1.pt` | 규칙 탐지 (`rule_detector`: 통학버스, 30 km/h 표지) | bus, speed_limit_30, traffic_sign | `0116f2280ffc79fb9550bf7d293dede2072322e54ec17a71dff86220efd1fad6` |

- `carla_c3_v1.pt` 기록: [docs/models/carla_c3_v1.md](../docs/models/carla_c3_v1.md). 해시는 `src/pp_bringup/config/final_validation_runtime.json`의 고정값과 같다.
- `rule_v1.pt`: `scripts/collect_rule_dataset.py`로 모은 데이터(`pp_datasets/rule_v1`)로 학습한 결과 `best.pt`(2026-12-13). 연구실에서는 같은 파일을 `~/pp_models/rule_v1.pt`로 쓴다. mAP50 약 0.72–0.77.
- 라이선스: Ultralytics YOLO(AGPL-3.0) 위에서 학습한 가중치이므로 저장소와 같은 AGPL-3.0.
