# carla_c3_v1.pt 확인 기록

> 후속 검증: 기존 Ultralytics 8.3.228·torch 2.5.1+cpu에서 이 해시의 실제 C3 모델 로딩과 합성 MCAP 샘플 추론에 성공했다. [D48 클라우드 기록](../results/day48_c3_cpu_sample_cloud_verified.json). [사용자 실제 bag 샘플 3장 추론](../results/day48_c3_cpu_sample_user_report.json)도 확인했고 전체/정확도 검증은 아직이며 아래는 최초 정적 검사 당시의 기록이다.

정리: 2026-11-08 KST. 사용자 ZIP 첨부를 정적으로 검사한 기록이다.

- 원본 ZIP: `pp_models-20261107T143203Z-1-001.zip`, 5,012,687바이트.
- ZIP SHA256: `1735d2aca01b7dadce587ddbf43f4a0b7920b4c8e44d2946b0b761591445e5a1`.
- 내용: `pp_models/carla_c3_v1.pt` 한 개, 5,605,594바이트.
- 모델 SHA256: `ef2e6fe4712e7d8cf3b3f1d1a02fc4f1e477845d972452670aecbb89aed98c41`.
- 내부 형식: PyTorch ZIP / Ultralytics DetectionModel, `yolo11n.yaml`, scale n.
- 출력 head nc와 names: COCO 80종. 0=person, 1=bicycle, 2=car 등이다. C3를 출력 클래스 수 3개로 해석하지 않는다. 프로젝트의 person 필터는 별도 설정이다.
- 저장 버전/시각: Ultralytics 8.4.202 / 2026-11-05 23:50:42 KST.
- 학습 설정 기록: c3_coco, imgsz 1280, epochs 설정 40, batch 11, AdamW, cls_remap=true, freeze 10.
- 체크포인트 내 지표: precision 0.78370, recall 0.55681, mAP50 0.59793, mAP50-95 0.40832. 이번 프로젝트 입력으로 재측정한 수치가 아니다.

외부·내부 ZIP CRC, 추출 모델의 원본 바이트 일치, tensor storage 503개의 저장 크기를 확인했다. 모델을 실행하거나 torch.load/pickle.load로 객체를 생성하지 않고 pickle opcode를 기호적으로 읽었다. 실제 로딩·추론 호환성과 검출 정확도는 아직 검증하지 않았다. 기존 CPU 환경의 Ultralytics 8.3.228과 기록 버전이 달라 사용 전 로딩 검사가 필요하다. 학습 데이터·분할을 재검증한 기록은 아니다.

원본 ZIP과 추출 모델은 클라우드 작업 공간에 별도 보관했고 Git에는 가중치를 추가하지 않는다. 다른 PC에서는 공유 폴더에서 받아 `~/pp_models/carla_c3_v1.pt`에 두고 위 SHA256과 대조한다. 공유 Drive의 현재 모델과 직접 첨부 모델이 같은 바이트인지는 별도로 확인해야 한다.

팀원 브랜치의 기본값은 C3/conf 0.6이며 기존 공식 YOLO11n 비교 설정은 conf 0.25다. 모델과 임계값이 달라진 실험을 기존 D44 Fusion 입력 진단이나 과거 공식 모델 검출 지표와 섞지 않는다. 원래 모델·기록·기준 설정은 이 문서 작업에서 변경하지 않았다.
