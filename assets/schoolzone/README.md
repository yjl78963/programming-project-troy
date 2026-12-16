# 스쿨존 소품 에셋 (CARLA 0.9.15)

Town10 한 바퀴 시나리오를 실제 한국 어린이 보호구역처럼 보이게 하려고 직접 만든 소품(props) 24종과, 그것을 CARLA 0.9.15 배포판에 넣기 위한 빌드·설치 과정을 정리한 폴더입니다.

- 만든 사람: 김재원
- 대상: CARLA 0.9.15 배포판 (연구실 PC `~/carla`)
- 스폰 이름: `static.prop.schoolzone*` (예: `static.prop.schoolzoneboard`)
- 모든 형상·텍스처는 스크립트로 직접 생성했습니다. 외부 3D 모델은 쓰지 않았습니다.

## 폴더 구성

| 경로 | 내용 |
|---|---|
| `tools/` | 텍스처·FBX 생성 스크립트 (Blender Python `bpy` + Pillow) |
| `Import/SchoolZone/` | CARLA `make import`용 원본: `SchoolZone.json` + `Props/<이름>/<이름>.fbx`(+ `_Diff.png`) |
| `package/SchoolZone_slim.tar.gz` | 연구실 배포판에 바로 푸는 설치 패키지 (`CarlaUE4/Content/SchoolZone`만 포함) |
| `build_notes/` | 소스 빌드 때 쓴 스크립트와 고친 부분 (`rebuild_v2.sh`, `Setup.sh.patch`) |
| `tests/` | 기숙사 PC에서 스폰·렌더를 확인한 테스트 스크립트 (`sz_test*.py`) |

## 소품 24종

원점은 모두 바닥 중심, 앞면(그림·글자 위쪽)은 로컬 +X 입니다.

### 노면 (차로 위)
| 이름 | 크기 | 내용 |
|---|---|---|
| `schoolzoneredlane` | 3.0 x 10 m | 빨간 바탕. 차로 중심에 차로마다 하나 → 차선·중앙선이 보임 |
| `schoolzoneredbase` / `schoolzoneredbasewide` | 3.5 / 7 x 10 m | 빨간 바탕 (중앙선 없는 골목용) |
| `schoolzoneredpatch` | 3.5 x 8 m | 빨간 바탕 + "어린이 보호구역" 글자 (초기 버전) |
| `schoolzonespeedcircle` | 지름 3 m | 흰 원 안 "30" |
| `schoolzonestartmark` / `schoolzoneendmark` | 3 x 6 m | "어린이보호구역 / 시작", "… / 끝" |
| `schoolzoneslowmark` / `schoolzonespeedmark` | 3 x 3 m | "천천히", "30" |
| `schoolzoneyellowcrosswalk` | 3.6 x 3 m | 노란 횡단보도 (차로 한 칸) |
| `schoolzonedropoffmark` | 2.5 x 10 m | 노란 테두리 + "어린이 승하차구역" (가장 바깥 차로 가장자리) |

### 길가·인도
| 이름 | 내용 |
|---|---|
| `schoolzoneboard` | 어린이 보호구역 표지판 (주의 삼각형 + 30 제한), 기둥 3.0 m |
| `schoolzoneendboard` | "어린이 보호구역 끝" 표지판 |
| `schoolzonenoparkboard` | 주정차 금지 표지판 |
| `schoolzonedropoffboard` | 어린이 승하차구역 표지판 |
| `schoolzonespeedwarnboard` | 과속경보 전광판 "현재속도 30 km/h", 기둥 3.4 m |
| `schoolzonecctvpole` | 불법주정차 단속 CCTV 기둥 4.5 m (팔·카메라가 +X) |
| `schoolzonefence` | 노란 보행자 방호울타리 한 칸 2 m |
| `schoolzonebollard` | 볼라드 0.85 m |
| `schoolzoneplanter` | 화단 1.6 x 0.6 m |
| `schoolzoneyellowcarpet` | 옐로카펫 (삼각 패널 2.2 m + 바닥 삼각) |
| `schoolzonefootprints` | 노란 발자국 한 쌍 |
| `schoolzonewall` | 학교 담장 한 칸 2 m |
| `schoolzonegate` | 학교 정문 기둥 2개 + 교명판 (가상의 학교명) |

## 배치 규칙

- **스폰 높이**: `world.ground_projection()`으로 구한 지면 z 에
  - 빨간 바탕 +1 cm, 흰 노면 글자 +1 cm (빨간 바탕 위면 +2 cm)
  - 승하차구역 노면·길가 소품 +3 cm, 발자국 +2 cm
  - 지면에 딱 붙이면 `try_spawn_actor`가 충돌로 실패함
- **yaw**: 노면 글자는 진행 방향 기준으로 읽힘. 반대 차로는 +180 (마주 오는 차 기준). 표지판은 차로 yaw +180 (다가오는 차를 봄)
- **방향별 표시**: 구간 입구 = 원 30 + 시작, 출구 = 끝. 같은 지점에서 들어오는 차로는 "시작", 나가는 차로는 "끝"
- **빨간 포장 방식 B**: 구간 전체가 아니라 진입부, 횡단보도 앞뒤, 통학버스 정차 구간에만 깔고, 횡단보도 줄무늬 위는 비움
- **길가 소품**: 맵의 Sidewalk 차로를 찾아 연석에서 0.3~0.5 m 안쪽 인도 위에 놓음 (도로 갓길에 놓이면 LiDAR가 장애물로 봄)

## 만드는 과정

1. `tools/`의 스크립트로 텍스처(PNG)와 FBX 생성 (Blender 4.x / `bpy`, 한글 폰트 Noto Sans CJK, SIL OFL)
2. 기숙사 PC Docker 컨테이너(Ubuntu 20.04)에서 Unreal Engine 4.26 CARLA 포크와 CARLA 0.9.15를 소스 빌드
3. `Import/SchoolZone/`을 `carla/Import/`에 두고 `build_notes/rebuild_v2.sh` 실행
   (`make import` → `Package.json` 경로 수정 → `make package ARGS="--packages=SchoolZone"`)
4. 결과 tar.gz에서 `CarlaUE4/Content/SchoolZone`만 다시 묶어 slim 패키지 생성
5. 같은 0.9.15 배포판 복사본에서 스폰·카메라 사진으로 확인 (`tests/`)
6. 연구실 `~/carla`에 설치: 기존 `SchoolZone` 폴더를 백업으로 옮기고 `cd ~/carla && tar -xzf SchoolZone_slim.tar.gz`

## 빌드 중 만난 문제와 해결

| 문제 | 원인 | 해결 |
|---|---|---|
| `Update.sh` 콘텐츠 403 | 옛 S3 저장소 폐쇄 | Bitbucket `carla-content` 저장소에서 커밋 `c5101a5` 받기 |
| UE 4.26 `Setup.sh` 403 | Epic CDN의 옛 의존 파일 주소 | Epic 4.26 브랜치의 `Engine/Build/Commit.gitdeps.xml`로 교체 |
| boost 다운로드 실패 | jfrog 배포 종료 | `archives.boost.io`로 주소 변경 (`build_notes/Setup.sh.patch`) |
| libpng 404 | sourceforge 경로 변경 | `libpng16/older-releases/` 경로로 변경 (`build_notes/Setup.sh.patch`) |
| 소품 스폰 `Unknown error` | UE가 메시 이름을 `<파일>_<오브젝트>`로 붙여 `Package.json` 경로와 다름 | import 후 경로를 `X_X.X_X`로 수정 (`rebuild_v2.sh`) |
| 표지판만 패키지에서 빠짐 | CARLA `PrepareAssetsForCookingCommandlet::ValidateStaticMesh`가 메시·재질 이름에 `sign`/`light`가 있으면 쿠킹 제외 | 이름을 `SchoolZoneBoard`로 변경 (모든 소품 이름에서 두 단어 금지) |
| 전체 패키지 221 MB | 쿠킹이 참조하는 CARLA·엔진 콘텐츠를 함께 묶음 → 설치 시 기존 파일 약 1,500개 덮어씀 | 우리 폴더만 담은 slim 패키지 사용 |

## 확인 결과

- 기숙사 PC(RTX 5060 Ti, 0.9.15 배포판 복사본): 24종 블루프린트 등록, 스폰·렌더 정상
- 연구실 회귀 주행 (Town10 한 바퀴 380 m)
  - 표지판 + 펜스: 완주 95.2 s, 충돌 0, 30 km/h 초과 0, 지연 p95 76 ms
  - + 빨간 노면: 완주 94.7 s, 충돌 0, 초과 0, 지연 p95 73 ms
  - v7 전체 배치 (rules14): 완주 __ s, 충돌 __, 초과 __, 지연 p95 __ ms  ← 결과 나오면 채우기
