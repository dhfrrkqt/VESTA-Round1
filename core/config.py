"""프로젝트 전체 설정. 숫자는 여기서만 수정합니다."""
import json
import os

BASE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))  # 프로젝트 루트

# ── 하드웨어 ──────────────────────────────
ROBOT_PORT = "/dev/ttyACM0"
CAMERA_NAME = "HJ_CAMERA"   # 카메라 장치 이름 (번호가 바뀌어도 이름으로 자동 탐색)
CAMERA_INDEX = 2            # 이름으로 못 찾을 때 쓰는 예비 번호
FRAME_W, FRAME_H = 640, 480

# ── 동작 파라미터 ─────────────────────────
MOVE_SPEED = 100            # 일반 이동 속도/가속도 (%)
MOVE_ACCEL = 100
SLOW_SPEED = 30             # 집기/내려놓기 직전 하강 속도 (%)
SLOW_ZONE = 25.0            # 내려갈 때 마지막 몇 mm만 천천히 (위쪽은 빠르게)
GRIP_DELAY = 0.6            # 그리퍼 동작 후 대기 시간 (초)
BLOCK_H = 25.0              # 블록 1개 높이 (mm) ← 자로 정확히 재서 수정 (층 높이 계산에 사용)

# ── 로봇 작동 한계 (스펙 기준, 여유를 두고 설정) ──
# 위반 좌표는 로봇에 보내기 전에 거부 → 알람(빨간 LED) 예방
WORK_R_MIN = 100.0          # 최소 반경 (mm)
WORK_R_MAX = 340.0          # 최대 반경 (mm)  스펙 340, 손으로 재 본 최대 343 (집는 높이에서)
Z_MAX = 150.0               # 이동 높이 상한 (mm). 추정치, 알람 나면 낮춤
J1_LIMIT = 85.0             # 베이스 회전 한계 (도)  스펙 ±90
J4_LIMIT = 130.0            # 손목 회전 한계 (도)    스펙 ±135

# ── 그리퍼 회전 (비스듬한 블록 대응) ──────
GRIP_ROT_SIGN = 1.0         # 반대로 돌면 -1.0 으로
GRIP_ROT_OFFSET = -40.2       # 항상 일정하게 어긋나면 그 각도만큼 보정

# ── 미션 (탑 쌓기) ────────────────────────
MAX_TOWER = 5               # 탑 최대 층수 (블록 5개면 5)
CARRY_H = 60.0              # 보드 위에서 블록을 들고 이동할 높이 = 집기 높이 + 이 값 (mm)
TOWER_CLEAR = 25.0          # 탑 위로 접근할 때 들고 있는 블록 바닥이 탑 윗면에서 뜨는 높이 (mm)
STACK_DROP = 1.5            # 내려놓을 때 띄우는 높이 (mm)
TOWER_Z0 = None             # 첫 층 손목 높이. None이면 집기 높이(pick_z) 기준으로 자동 계산
TOWER_Z_ADJ = 0.0           # 탑 높이 미세 조정 (mm). 블록이 눌리면 +, 위에서 떨어지면 -
TIME_LIMIT = 300.0          # 제한 시간 (초). 넘으면 중단
MAX_RETRY = 2               # 같은 블록 집기 실패 시 재시도 횟수

# ── YOLO ──────────────────────────────────
MODEL_PATH = os.path.join(BASE_DIR, "models", "best.pt")
CLASS_NAMES = ["blue", "orange", "purple", "red", "yellow"]  # data.yaml과 같은 순서
CONF_THRES = 0.5            # 이 신뢰도 미만 검출은 무시
VOTE_FRAMES = 5             # 다수결에 쓸 프레임 수
CAM_SETTLE = 0.4            # 촬영 자세 도착 후 화면이 안정될 때까지 버리는 시간 (초)
SUPPLY_ROI = None           # 공급 구역만 보려면 (x1, y1, x2, y2) 픽셀 좌표

# ── 파일 경로 ─────────────────────────────
DATA_DIR = os.path.join(BASE_DIR, "data")
POSITIONS_FILE = os.path.join(DATA_DIR, "positions.json")  # 티칭한 위치
COLORS_FILE = os.path.join(DATA_DIR, "colors.json")        # (HSV 방식 사용 시) 색 범위
CALIB_FILE = os.path.join(DATA_DIR, "calib.json")          # 카메라-로봇 변환
os.makedirs(DATA_DIR, exist_ok=True)


# ── JSON 입출력 도우미 ────────────────────
def load_json(path, default=None):
    if not os.path.exists(path):
        return default
    with open(path, encoding="utf-8") as f:
        return json.load(f)


def save_json(path, data):
    with open(path, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2, ensure_ascii=False)
GRIP_STYLE = "calibrated"
