"""손으로 팔을 움직이며 실제로 닿는 범위를 기록하는 도구. (로봇은 명령으로 움직이지 않음)

사용법
 1) 실행 후, 팔의 잠금 해제 버튼을 누른 채 손으로 팔을 움직입니다.
    ※ 풀면 팔이 처질 수 있으니 반드시 손으로 받치세요.
 2) 바닥 근처(블록 집는 높이)와 위쪽 높이에서, 작업할 지점들을 천천히 돌아봅니다.
 3) 끝나면 Ctrl+C 를 '한 번만' 누르세요. (여러 번 누르면 종료가 꼬입니다)
"""
import math
import os
import signal
import time

from core import config
from core.robot import Robot

SAVE_PATH = os.path.join(config.DATA_DIR, "workspace.json")
BIN = 20  # 높이 구간 (mm)

stop = False


def on_sigint(sig, frame):
    # 예외를 던지지 않고 깃발만 세움 → 통신 도중에 끊겨 잠금이 걸리는 문제 방지
    global stop
    stop = True


signal.signal(signal.SIGINT, on_sigint)

robot = Robot()
robot.grip_open()   # 실제 집기 때와 같은 상태(열림)에서 측정
print("그리퍼를 열었습니다.")

min_v = {"x": 1e9, "y": 1e9, "z": 1e9}
max_v = {"x": -1e9, "y": -1e9, "z": -1e9}
rad_range = [1e9, -1e9]
ang_range = [1e9, -1e9]
reach_by_z = {}   # 높이 구간별 (최소반경, 최대반경)


def save():
    config.save_json(SAVE_PATH, {
        "x": [min_v["x"], max_v["x"]], "y": [min_v["y"], max_v["y"]],
        "z": [min_v["z"], max_v["z"]], "radius": rad_range, "j1": ang_range,
        "reach_by_z": {str(k): v for k, v in reach_by_z.items()}})


def summary():
    print("\n\n── 기록된 범위 ──")
    print(f"x: {min_v['x']:.0f} ~ {max_v['x']:.0f}   y: {min_v['y']:.0f} ~ {max_v['y']:.0f}   "
          f"z: {min_v['z']:.0f} ~ {max_v['z']:.0f}")
    print(f"반경: {rad_range[0]:.0f} ~ {rad_range[1]:.0f} mm    "
          f"J1: {ang_range[0]:.0f}° ~ {ang_range[1]:.0f}°")
    print("\n높이 구간별 반경 (실제 닿은 범위):")
    for b in sorted(reach_by_z):
        lo, hi = reach_by_z[b]
        print(f"  z {b:4d} ~ {b + BIN:4d} : {lo:5.0f} ~ {hi:5.0f} mm")
    print(f"\n저장: {SAVE_PATH}")
    print("\n[config.py 추천값 (측정 끝에서 5~10mm 안쪽)]")
    print(f"WORK_R_MAX = {rad_range[1] - 8:.0f}")
    print(f"Z_MAX = {max_v['z'] - 5:.0f}")


print("\n기록 중... (끝나면 Ctrl+C 한 번)\n")
last_save = time.time()
while not stop:
    x, y, z, _ = robot.pose()
    rad = math.hypot(x, y)
    ang = math.degrees(math.atan2(y, x))
    for k, v in (("x", x), ("y", y), ("z", z)):
        min_v[k] = min(min_v[k], v)
        max_v[k] = max(max_v[k], v)
    rad_range = [min(rad_range[0], rad), max(rad_range[1], rad)]
    ang_range = [min(ang_range[0], ang), max(ang_range[1], ang)]
    b = int(math.floor(z / BIN) * BIN)
    lo, hi = reach_by_z.get(b, (1e9, -1e9))
    reach_by_z[b] = (min(lo, rad), max(hi, rad))
    print(f"\rx={x:6.1f} y={y:6.1f} z={z:6.1f}  반경={rad:5.1f}  J1={ang:5.1f}°   ",
          end="", flush=True)
    if time.time() - last_save > 3:     # 3초마다 자동 저장
        save()
        last_save = time.time()
    time.sleep(0.1)

# 결과를 먼저 출력·저장한 뒤에 연결을 닫음 (닫다가 멈춰도 결과는 남음)
save()
summary()
try:
    robot.close()
except Exception as e:
    print("연결 종료 중 오류(무시해도 됨):", e)