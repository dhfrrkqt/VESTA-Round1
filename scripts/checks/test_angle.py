"""블록 각도 인식 + 그리퍼 회전 테스트.

촬영 자세에서 화면에 각 블록의 각도(yaw)가 표시됩니다.
  왼쪽 클릭  : 그 블록 위 15mm까지 '회전한 채로' 가서 집게가 블록 면과 나란한지 눈으로 확인
  오른쪽 클릭 : 회전해서 실제로 집었다가 같은 자리에 내려놓기
  q          : 종료
"""
import time

import cv2
import numpy as np

from core.angle import block_pixel_angle, block_yaw_robot
from core.camera import open_camera, load_calib, pixel_to_robot
from core.detector import BlockDetector
from core.robot import Robot

calib = load_calib()
H, pick_z = calib["H"], calib["pick_z"]
safe_z = pick_z + 60

robot = Robot()
det = BlockDetector()
robot.go_named("look")
cap = open_camera()

clicks = []
WIN = "angle test (L: hover, R: pick/place, q: quit)"


def on_mouse(e, x, y, f, p):
    if e == cv2.EVENT_LBUTTONDOWN:
        clicks.append(("hover", x, y))
    elif e == cv2.EVENT_RBUTTONDOWN:
        clicks.append(("pick", x, y))


cv2.namedWindow(WIN)
cv2.setMouseCallback(WIN, on_mouse)
print(__doc__)


def fresh_frame():
    for _ in range(5):
        cap.grab()
    ok, f = cap.read()
    return f if ok else None


try:
    while True:
        ok, frame = cap.read()
        if not ok:
            continue
        disp = frame.copy()
        dets = det.detect(frame)
        for d in dets:
            yaw, reliable = block_yaw_robot(frame, d, H)
            info = block_pixel_angle(frame, d["box"])
            x1, y1, x2, y2 = map(int, d["box"])
            col = (0, 255, 0) if reliable else (0, 165, 255)
            cv2.rectangle(disp, (x1, y1), (x2, y2), col, 1)
            if info:
                a = np.radians(info["angle"])
                u, v = int(d["u"]), int(d["v"])
                cv2.line(disp, (u, v), (int(u + 28 * np.cos(a)), int(v + 28 * np.sin(a))), (0, 0, 255), 2)
            cv2.putText(disp, f"{d['color']} {yaw:+.0f}{'' if reliable else '?'}", (x1, y1 - 5),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 2)
        cv2.imshow(WIN, disp)

        if clicks:
            mode, cu, cv_ = clicks.pop()
            clicks.clear()
            frame = fresh_frame()
            dets = det.detect(frame) if frame is not None else []
            if not dets:
                print("블록이 검출되지 않았습니다.")
            else:
                d = min(dets, key=lambda d: (d["u"] - cu) ** 2 + (d["v"] - cv_) ** 2)
                yaw, reliable = block_yaw_robot(frame, d, H)
                x, y = pixel_to_robot(H, d["u"], d["v"])
                r = robot.grip_angle(yaw) if reliable else None
                print(f"[{mode}] {d['color']}  yaw={yaw:+.1f}°  신뢰={'O' if reliable else 'X(회전 안 함)'}  "
                      f"로봇 ({x:.1f}, {y:.1f})  손목 R={r if r is not None else robot.r:.1f}")
                try:
                    if mode == "hover":
                        robot.travel(x, y, pick_z + 15, safe_z, r=r)
                        time.sleep(2.5)       # 눈으로 확인할 시간
                    else:
                        robot.pick(x, y, pick_z, safe_z, r=r)
                        robot.place(x, y, pick_z + 2, safe_z, r=r)
                except ValueError as e:
                    print("이동 거부:", e)
            robot.go_named("look")
            for _ in range(5):
                cap.grab()

        if cv2.waitKey(1) & 0xFF == ord("q"):
            break
finally:
    try:
        robot.go_named("look")
    finally:
        robot.close()
        cap.release()
        cv2.destroyAllWindows()
