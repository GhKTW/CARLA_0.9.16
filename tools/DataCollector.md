# CARLA Data Collector — 데이터 구조

`dataCollector.py`로 수집한 데이터의 폴더/파일 구조 설명입니다.

## 개요

- **차량(ego):** Tesla Model 3
- **센서 위치:** 차량 전방 3곳 (nuScenes 전방 카메라와 유사) — FL / F / FR
- **이미지 크기:** 960 × 720, FOV 70°
- **취득 주기:** 10 Hz (동기 모드)
- **취득 길이:** R 키 입력 시 8초간 = 80프레임 캡처 후 자동 종료
- **수집 모달리티:** RGB / Semantic Segmentation(CityScapes) / Cosmos Visualization / Depth

센서 위치(차량 기준, CARLA 좌표계 x=전방·y=우·z=상):

| 위치 | 의미        | x    | y    | z   | yaw   |
|------|-------------|------|------|-----|-------|
| FL   | FRONT_LEFT  | 1.3  | -0.5 | 1.5 | -55°  |
| F    | FRONT       | 1.5  | 0.0  | 1.5 | 0°    |
| FR   | FRONT_RIGHT | 1.3  | 0.5  | 1.5 | +55°  |

## 폴더 구조

수집을 시작할 때마다 `carlaData_<n>` 폴더가 새로 생성됩니다. `<n>`은 기준 폴더에
이미 존재하는 `carlaData_*` 중 가장 큰 번호 + 1 입니다.

```
carlaData_<n>/
├─ rgbImage/
│  ├─ rgbImage_FL/        000000.png ~ 000079.png
│  ├─ rgbImage_F/         000000.png ~ 000079.png
│  └─ rgbImage_FR/        000000.png ~ 000079.png
├─ segImage/
│  ├─ segImage_FL/        000000.png ~ 000079.png
│  ├─ segImage_F/         000000.png ~ 000079.png
│  └─ segImage_FR/        000000.png ~ 000079.png
├─ cosmosVisImage/
│  ├─ cosmosVisImage_FL/  000000.png ~ 000079.png
│  ├─ cosmosVisImage_F/   000000.png ~ 000079.png
│  └─ cosmosVisImage_FR/  000000.png ~ 000079.png
└─ depthImage/
   ├─ depthImage_FL/      000000.png ~ 000079.png
   ├─ depthImage_F/       000000.png ~ 000079.png
   └─ depthImage_FR/      000000.png ~ 000079.png
```

- 활성화된 모달리티(상단 `COLLECT_*` 플래그)만 폴더가 생성됩니다.
- 파일명은 `000000.png` ~ `000079.png` (6자리 0-패딩 프레임 인덱스).

## 프레임 동기화

모든 센서는 동기 모드에서 동일한 시뮬레이션 틱에 캡처되므로,
**모든 모달리티/위치에서 같은 파일명(같은 인덱스)은 같은 시점의 데이터**입니다.

예: `rgbImage_F/000012.png`, `segImage_F/000012.png`, `depthImage_FL/000012.png`,
`cosmosVisImage_FR/000012.png` 는 모두 13번째 프레임(t = 1.2초)의 동일 순간입니다.

## 각 모달리티 설명

- **rgbImage** — 일반 RGB 카메라 이미지.
- **segImage** — Semantic Segmentation, CityScapes 팔레트로 색상화되어 저장.
- **cosmosVisImage** — Cosmos Visualization. 디스플레이와 동일한 디코드 경로로 저장.
- **depthImage** — Depth. 기본 `raw` 모드는 거리값이 RGB 채널에 인코딩됨.
  실제 거리는 다음으로 복원:
  ```
  normalized = (R + G * 256 + B * 256 * 256) / (256^3 - 1)
  meters     = 1000 * normalized
  ```
  `DEPTH_COLOR_MODE`를 `'log'` / `'gray'`로 바꾸면 시각화용 그레이스케일로 저장됩니다.

## 조작 키 (요약)

| 키        | 동작 |
|-----------|------|
| W/S/A/D   | 주행 (throttle/brake/steer) |
| P         | 오토파일럿 토글 (수집 중 차량을 움직이려면 권장) |
| TAB       | 디스플레이 카메라 위치 변경 |
| N / 1~4   | 디스플레이 센서 변경 (RGB / Seg / Cosmos / Depth) |
| **R**     | **데이터 수집 시작 (8초 후 자동 종료)** |
| ESC       | 종료 |

## 주요 설정 (`dataCollector.py` 상단)

| 변수 | 설명 | 기본값 |
|------|------|--------|
| `COLLECT_RGB / SEG / COSMOS / DEPTH` | 각 모달리티 취득 여부 | 모두 `True` |
| `IMAGE_WIDTH` / `IMAGE_HEIGHT` | 이미지 크기 | 960 × 720 |
| `CAMERA_FOV` | 수평 화각(도) | 70.0 |
| `COLLECT_HZ` | 취득 주기 | 10 |
| `COLLECT_DURATION` | 취득 길이(초) | 8.0 |
| `DEPTH_COLOR_MODE` | depth 저장 방식 (`raw`/`log`/`gray`) | `raw` |
| `OUTPUT_BASE_DIR` | `carlaData_n` 생성 위치 | `.` (현재 폴더) |# CARLA Data Collector — 데이터 구조

`dataCollector.py`로 수집한 데이터의 폴더/파일 구조 설명입니다.

## 개요

- **차량(ego):** Tesla Model 3
- **센서 위치:** 차량 전방 3곳 (nuScenes 전방 카메라와 유사) — FL / F / FR
- **이미지 크기:** 960 × 720, FOV 70°
- **취득 주기:** 10 Hz (동기 모드)
- **취득 길이:** R 키 입력 시 8초간 = 80프레임 캡처 후 자동 종료
- **수집 모달리티:** RGB / Semantic Segmentation(CityScapes) / Cosmos Visualization / Depth

센서 위치(차량 기준, CARLA 좌표계 x=전방·y=우·z=상):

| 위치 | 의미        | x    | y    | z   | yaw   |
|------|-------------|------|------|-----|-------|
| FL   | FRONT_LEFT  | 1.3  | -0.5 | 1.5 | -55°  |
| F    | FRONT       | 1.5  | 0.0  | 1.5 | 0°    |
| FR   | FRONT_RIGHT | 1.3  | 0.5  | 1.5 | +55°  |

## 폴더 구조

수집을 시작할 때마다 `carlaData_<n>` 폴더가 새로 생성됩니다. `<n>`은 기준 폴더에
이미 존재하는 `carlaData_*` 중 가장 큰 번호 + 1 입니다.

```
carlaData_<n>/
├─ rgbImage/
│  ├─ rgbImage_FL/        000000.png ~ 000079.png
│  ├─ rgbImage_F/         000000.png ~ 000079.png
│  └─ rgbImage_FR/        000000.png ~ 000079.png
├─ segImage/
│  ├─ segImage_FL/        000000.png ~ 000079.png
│  ├─ segImage_F/         000000.png ~ 000079.png
│  └─ segImage_FR/        000000.png ~ 000079.png
├─ cosmosVisImage/
│  ├─ cosmosVisImage_FL/  000000.png ~ 000079.png
│  ├─ cosmosVisImage_F/   000000.png ~ 000079.png
│  └─ cosmosVisImage_FR/  000000.png ~ 000079.png
└─ depthImage/
   ├─ depthImage_FL/      000000.png ~ 000079.png
   ├─ depthImage_F/       000000.png ~ 000079.png
   └─ depthImage_FR/      000000.png ~ 000079.png
```

- 활성화된 모달리티(상단 `COLLECT_*` 플래그)만 폴더가 생성됩니다.
- 파일명은 `000000.png` ~ `000079.png` (6자리 0-패딩 프레임 인덱스).

## 프레임 동기화

모든 센서는 동기 모드에서 동일한 시뮬레이션 틱에 캡처되므로,
**모든 모달리티/위치에서 같은 파일명(같은 인덱스)은 같은 시점의 데이터**입니다.

예: `rgbImage_F/000012.png`, `segImage_F/000012.png`, `depthImage_FL/000012.png`,
`cosmosVisImage_FR/000012.png` 는 모두 13번째 프레임(t = 1.2초)의 동일 순간입니다.

## 각 모달리티 설명

- **rgbImage** — 일반 RGB 카메라 이미지.
- **segImage** — Semantic Segmentation, CityScapes 팔레트로 색상화되어 저장.
- **cosmosVisImage** — Cosmos Visualization. 디스플레이와 동일한 디코드 경로로 저장.
- **depthImage** — Depth. 기본 `raw` 모드는 거리값이 RGB 채널에 인코딩됨.
  실제 거리는 다음으로 복원:
  ```
  normalized = (R + G * 256 + B * 256 * 256) / (256^3 - 1)
  meters     = 1000 * normalized
  ```
  `DEPTH_COLOR_MODE`를 `'log'` / `'gray'`로 바꾸면 시각화용 그레이스케일로 저장됩니다.

## 조작 키 (요약)

| 키        | 동작 |
|-----------|------|
| W/S/A/D   | 주행 (throttle/brake/steer) |
| P         | 오토파일럿 토글 (수집 중 차량을 움직이려면 권장) |
| TAB       | 디스플레이 카메라 위치 변경 |
| N / 1~4   | 디스플레이 센서 변경 (RGB / Seg / Cosmos / Depth) |
| **R**     | **데이터 수집 시작 (8초 후 자동 종료)** |
| ESC       | 종료 |

## 주요 설정 (`dataCollector.py` 상단)

| 변수 | 설명 | 기본값 |
|------|------|--------|
| `COLLECT_RGB / SEG / COSMOS / DEPTH` | 각 모달리티 취득 여부 | 모두 `True` |
| `IMAGE_WIDTH` / `IMAGE_HEIGHT` | 이미지 크기 | 960 × 720 |
| `CAMERA_FOV` | 수평 화각(도) | 70.0 |
| `COLLECT_HZ` | 취득 주기 | 10 |
| `COLLECT_DURATION` | 취득 길이(초) | 8.0 |
| `DEPTH_COLOR_MODE` | depth 저장 방식 (`raw`/`log`/`gray`) | `raw` |
| `OUTPUT_BASE_DIR` | `carlaData_n` 생성 위치 | `.` (현재 폴더) |