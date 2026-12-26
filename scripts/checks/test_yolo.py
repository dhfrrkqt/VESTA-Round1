"""학습한 YOLO 모델 실시간 테스트.
화면에 색/신뢰도/로봇 좌표 표시.  s: 다수결 검출 결과 출력  q: 종료
"""
import time

import cv2

from core import config
from core.camera import open_camera, load_calib, pixel_to_robot
from core.detector import BlockDetector

DRAW = {"red": (0, 0, 255), "yellow": (0, 255, 255), "blue": (255, 0, 0),
        "green": (0, 200, 0), "orange": (0, 140, 255), "purple": (200, 0, 200)}

det = BlockDetector()
cap = open_camera()
try:
    H = load_calib()["H"]
except RuntimeError:
    H = None
    print("캘리브레이션 파일이 없어 로봇 좌표는 표시하지 않습니다.")

while True:
    ok, frame = cap.read()
    if not ok:
        continue
    t0 = time.time()
    dets = det.detect(frame)
    ms = (time.time() - t0) * 1000

    for d in dets:
        x1, y1, x2, y2 = map(int, d["box"])
        c = DRAW.get(d["color"], (255, 255, 255))
        cv2.rectangle(frame, (x1, y1), (x2, y2), c, 2)
        label = f"{d['color']} {d['conf']:.2f}"
        if H is not None:
            x, y = pixel_to_robot(H, d["u"], d["v"])
            label += f" ({x:.0f},{y:.0f})"
        cv2.putText(frame, label, (x1, y1 - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.5, c, 2)

    if config.SUPPLY_ROI:
        rx1, ry1, rx2, ry2 = config.SUPPLY_ROI
        cv2.rectangle(frame, (rx1, ry1), (rx2, ry2), (200, 200, 200), 1)
    cv2.putText(frame, f"{ms:.0f} ms  blocks: {len(dets)}", (10, 25),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
    cv2.imshow("YOLO test (s: stable, q: quit)", frame)

    key = cv2.waitKey(1) & 0xFF
    if key == ord("s"):
        res, _ = det.detect_stable(cap)
        print("── 다수결 결과 ──")
        for r in res:
            print(f"  {r['color']:8s} 일치율 {r['agree']:.0%}  conf {r['conf']:.2f}  "
                  f"pixel ({r['u']:.0f},{r['v']:.0f})")
    elif key in (ord("q"), 27):
        break

cap.release()
cv2.destroyAllWindows()
