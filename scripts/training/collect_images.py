"""로봇 카메라로 학습용 이미지 수집.
SPACE: 한 장 저장 / a: 자동 저장 켜기·끄기(1초마다) / q: 종료
"""
import os
import time

import cv2

from core import config
from core.camera import open_camera

SAVE_DIR = os.path.join(config.BASE_DIR, "dataset", "raw")
os.makedirs(SAVE_DIR, exist_ok=True)

cap = open_camera()
count = len(os.listdir(SAVE_DIR))
auto, last = False, 0.0
print(__doc__)

while True:
    ok, frame = cap.read()
    if not ok:
        continue

    disp = frame.copy()
    cv2.putText(disp, f"saved: {count}  {'AUTO' if auto else ''}", (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
    cv2.imshow("collect", disp)

    key = cv2.waitKey(1) & 0xFF
    save = key == ord(" ")
    if key == ord("a"):
        auto = not auto
    elif key in (ord("q"), 27):
        break
    if auto and time.time() - last >= 1.0:
        save = True

    if save:
        path = os.path.join(SAVE_DIR, f"img_{time.strftime('%Y%m%d_%H%M%S')}_{count:04d}.jpg")
        cv2.imwrite(path, frame)  # 글자 없는 원본 저장
        count += 1
        last = time.time()

cap.release()
cv2.destroyAllWindows()
