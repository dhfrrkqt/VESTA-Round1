# DOBOT + YOLO 블록 스태킹 로봇팔

DOBOT Magician Lite와 YOLOv8 기반 비전 인식을 결합해 색상 블록을 분류하고 지정 위치에 쌓는 로봇팔 프로젝트입니다.

| 항목 | 내용 |
|---|---|
| 하드웨어 | DOBOT Magician Lite, USB 카메라, 흡착/그리퍼 |
| 소프트웨어 | Python 3, Ultralytics YOLOv8, OpenCV, NumPy, PyDobot |
| 실행 기준 | 모든 명령은 저장소 루트에서 모듈(`python -m ...`) 형태로 실행 |


## 개요

VESTA Labs Round 1에서 분리한 프로젝트 코드입니다.

- 카메라 영상에서 YOLOv8 모델(`models/best.pt`)로 블록 위치와 클래스를 검출하고, 각도 추정을 수행합니다.
- 사전 캘리브레이션 데이터(`data/calib.json`, `data/positions.json`, `data/workspace.json`)를 기반으로 픽셀 좌표를 로봇 작업 좌표로 변환합니다.
- 지정된 제외 색상을 필터링하면서 목표 위치에 블록을 순차 적재합니다.

## 시스템 구조

```text
USB 카메라 ──▶ core/camera.py ──▶ core/detector.py (YOLO best.pt)
                                         │ 검출 박스 + core/angle.py (회전 각도)
                                         ▼
              data/calib.json ──▶ scripts/mission/mission1.py ──▶ core/robot.py (PyDobot) ──▶ DOBOT Magician Lite
```

## 디렉터리 구성

| 경로 | 설명 |
|---|---|
| `core/` | 공용 모듈 (`config.py`, `robot.py`, `camera.py`, `detector.py`, `angle.py`, `preview.py`, `teach.py`) |
| `scripts/mission/` | 메인 미션 실행 스크립트 (`mission1.py`) |
| `scripts/calibration/` | 카메라-로봇 좌표 보정, 그리퍼 보정, HSV 튜닝, 작업영역 탐색 (`calibrate.py`, `calibrate_grip.py`, `fix_offset.py`, `hsv_tuner.py`, `probe_workspace.py`, `refit_calib.py`, `verify_calib.py`) |
| `scripts/training/` | 학습 이미지 수집 및 데이터셋 분할 (`collect_images.py`, `split_dataset.py`, `split_roboflow.py`) |
| `scripts/checks/` | 카메라·DOBOT·그리퍼·YOLO·각도 단위 점검 도구 (`check_cam.py`, `view_cam.py`, `test_dobot.py`, `test_gripper.py`, `test_yolo.py`, `test_angle.py`) |
| `scripts/diagnostics/` | 시리얼 통신 진단, 알람 조회 및 실행 로그 래퍼 (`diag_comm.py`, `alarm_tool.py`, `run_logged.py`) |
| `data/` | 캘리브레이션·티칭·작업영역 JSON (`calib.json`, `positions.json`, `workspace.json`) |
| `models/` | 학습 완료 YOLO 가중치 (`best.pt`) |
| `dataset/` | Roboflow 기반 학습 데이터셋 |
| `training_results/` | YOLO 학습 설정(`args.yaml`), 지표(`results.csv`), 혼동 행렬 및 검증 이미지 |

## 환경 구성 및 실행

### 1. 의존성 설치

```bash
cd VESTA-Round1
pip install -r requirements.txt
```

### 2. 하드웨어 점검 및 캘리브레이션

```bash
# 카메라·DOBOT·YOLO 동작 확인
python -m scripts.checks.check_cam
python -m scripts.checks.test_dobot
python -m scripts.checks.test_yolo

# 좌표 캘리브레이션 및 검증
python -m scripts.calibration.calibrate
python -m scripts.calibration.verify_calib
```

### 3. 미션 실행

```bash
# 기본 미션 실행 (필요 시 --reject 옵션으로 제외 색상 지정)
python -m scripts.mission.mission1 --reject red blue

# 실행 로그를 남기며 진단 모드로 실행
python -m scripts.diagnostics.run_logged scripts/mission/mission1.py
```

## 테스트 및 진단

- **통신 이상 확인**: `python -m scripts.diagnostics.diag_comm`
- **로봇 알람 확인/해제**: `python -m scripts.diagnostics.alarm_tool`
- **각도·그리퍼 개별 확인**: `python -m scripts.checks.test_angle`, `python -m scripts.checks.test_gripper`

## 데이터셋

Roboflow 데이터셋의 라이선스 및 출처 정보는 [README.dataset.txt](dataset/roboflow/README.dataset.txt)를 참고하세요.


학습 이미지 414장(Train 333장 / Validation 81장)은 [압축 파일](dataset/roboflow/round1_dataset_images.zip)에 원본 그대로 포함되어 있습니다. 라벨과 설정 파일은 저장소에 직접 포함했습니다. 학습 전 저장소 루트에서 다음 명령을 실행하여 이미지 폴더를 복원하세요. 별도의 영상 파일은 포함하지 않았습니다.

```bash
python -m zipfile -e dataset/roboflow/round1_dataset_images.zip dataset/roboflow
```
