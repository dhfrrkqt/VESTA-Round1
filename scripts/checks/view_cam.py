"""로봇 카메라 실시간 화면 + 현재 로봇 좌표 표시 (로봇은 움직이지 않음).
  s: 현재 화면 저장 / q: 종료
  python -m scripts.checks.view_cam --no-robot   로봇 연결 없이 카메라만 보기
"""
import sys
import time

import cv2

from core.camera import open_camera

use_robot = "--no-robot" not in sys.argv
robot = None
if use_robot:
    from core.robot import Robot
    robot = Robot()

cap = open_camera()
text, last = "", 0.0
n = 0
try:
    while True:
        ok, frame = cap.read()
        if not ok:
            continue
        if robot and time.time() - last > 0.3:      # 좌표는 0.3초마다만 읽음
            x, y, z, r = robot.pose()
            text = f"x={x:.1f} y={y:.1f} z={z:.1f} r={r:.1f}"
            last = time.time()
        cv2.putText(frame, text, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        cv2.imshow("camera view (s: save, q: quit)", frame)
        key = cv2.waitKey(1) & 0xFF
        if key == ord("s"):
            cv2.imwrite(f"view_{n}.jpg", frame)
            print(f"저장: view_{n}.jpg  ({text})")
            n += 1
        elif key in (ord("q"), 27):
            break
finally:
    cap.release()
    cv2.destroyAllWindows()
    if robot:
        robot.dev.close()
