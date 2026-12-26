"""트랙바로 색상별 HSV 범위를 찾아 data/colors.json 에 저장."""
import json

import cv2
import numpy as np

from core import config
from core.camera import open_camera

WIN = "HSV Tuner (s:save d:delete l:list q:quit)"
colors = config.load_json(config.COLORS_FILE, {})
last_hsv = None


def on_mouse(event, x, y, flags, param):
    # 왼쪽 원본 화면을 클릭하면 그 픽셀의 HSV 값을 출력
    if event == cv2.EVENT_LBUTTONDOWN and last_hsv is not None:
        if x < last_hsv.shape[1]:
            h, s, v = last_hsv[y, x]
            print(f"({x},{y}) HSV = {h}, {s}, {v}")


cap = open_camera()
cv2.namedWindow(WIN)
cv2.setMouseCallback(WIN, on_mouse)
for name, init, mx in [("H_min", 0, 179), ("H_max", 179, 179),
                       ("S_min", 80, 255), ("S_max", 255, 255),
                       ("V_min", 60, 255), ("V_max", 255, 255)]:
    cv2.createTrackbar(name, WIN, init, mx, lambda v: None)

kernel = np.ones((5, 5), np.uint8)
while True:
    ok, frame = cap.read()
    if not ok:
        continue
    hsv = cv2.cvtColor(cv2.GaussianBlur(frame, (5, 5), 0), cv2.COLOR_BGR2HSV)
    last_hsv = hsv

    g = lambda n: cv2.getTrackbarPos(n, WIN)
    lo = np.array([g("H_min"), g("S_min"), g("V_min")])
    hi = np.array([g("H_max"), g("S_max"), g("V_max")])

    mask = cv2.inRange(hsv, lo, hi)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    view = cv2.bitwise_and(frame, frame, mask=mask)
    cv2.putText(view, f"lo={lo.tolist()} hi={hi.tolist()}", (10, 25),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
    cv2.imshow(WIN, np.hstack([frame, view]))

    key = cv2.waitKey(1) & 0xFF
    if key == ord("s"):
        name = input("저장할 색 이름 (예: red, blue): ").strip()
        if name:
            colors.setdefault(name, []).append([lo.tolist(), hi.tolist()])
            config.save_json(config.COLORS_FILE, colors)
            print(f"'{name}' 범위 추가 (현재 {len(colors[name])}개)")
    elif key == ord("d"):
        name = input("삭제할 색 이름: ").strip()
        colors.pop(name, None)
        config.save_json(config.COLORS_FILE, colors)
        print(f"'{name}' 삭제")
    elif key == ord("l"):
        print(json.dumps(colors, indent=2, ensure_ascii=False))
    elif key in (ord("q"), 27):
        break

cap.release()
cv2.destroyAllWindows()
