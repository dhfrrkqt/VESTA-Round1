"""캘리브레이션 검증.
촬영 자세에서 블록을 클릭:
  왼쪽 클릭  → 그 블록 위 15mm로 갔다가 촬영 자세로 복귀
  오른쪽 클릭 → 실제로 집었다가 같은 자리에 내려놓고 복귀
q: 종료
"""
import cv2

from core.camera import open_camera, load_calib, pixel_to_robot
from core.detector import BlockDetector
from core.robot import Robot

calib = load_calib()
H, pick_z = calib["H"], calib["pick_z"]
safe_z = pick_z + 60

robot = Robot()
det = BlockDetector()
clicks = []


def on_mouse(e, x, y, f, p):
    if e == cv2.EVENT_LBUTTONDOWN:
        clicks.append(("hover", x, y))
    elif e == cv2.EVENT_RBUTTONDOWN:
        clicks.append(("pick", x, y))


robot.go_named("look")
cap = open_camera()
WIN = "verify (L: hover, R: pick test, q: quit)"
cv2.namedWindow(WIN)
cv2.setMouseCallback(WIN, on_mouse)
print(__doc__)

try:
    while True:
        ok, frame = cap.read()
        if not ok:
            continue
        dets = det.detect(frame)
        for d in dets:
            x1, y1, x2, y2 = map(int, d["box"])
            cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
            cv2.circle(frame, (int(d["u"]), int(d["v"])), 4, (0, 0, 255), -1)
        cv2.imshow(WIN, frame)

        if clicks:
            mode, cu, cv_ = clicks.pop()
            clicks.clear()
            # 클릭 지점과 가장 가까운 블록 중심으로 보정
            if dets:
                d = min(dets, key=lambda d: (d["u"] - cu) ** 2 + (d["v"] - cv_) ** 2)
                cu, cv_ = d["u"], d["v"]
            x, y = pixel_to_robot(H, cu, cv_)
            print(f"[{mode}] 픽셀 ({cu:.0f},{cv_:.0f}) → 로봇 ({x:.1f}, {y:.1f})")
            try:
                if mode == "hover":
                    robot.travel(x, y, pick_z + 15, safe_z)
                    cv2.waitKey(1500)
                else:
                    robot.pick(x, y, pick_z, safe_z)
                    robot.place(x, y, pick_z + 2, safe_z)
            except ValueError as e:
                print("이동 거부:", e)
            robot.go_named("look")
            for _ in range(5):
                cap.grab()  # 이동 중 쌓인 화면 버리기

        if cv2.waitKey(1) & 0xFF == ord("q"):
            break
finally:
    robot.go_named("look")
    robot.close()
    cap.release()
    cv2.destroyAllWindows()
