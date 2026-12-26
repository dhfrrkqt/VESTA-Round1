"""카메라-로봇 캘리브레이션 (YOLO 블록 중심 사용).

1) 로봇이 'look' 촬영 자세로 이동
2) YOLO가 블록 중심 픽셀을 자동으로 찾음
3) 같은 번호 순서로 그리퍼를 각 블록을 '집는 위치'에 맞추고 'ok'
4) 필요하면 블록을 옮겨서 한 라운드 더 → 점이 많을수록 정확
"""
import cv2
import numpy as np

from core import config
from core.camera import open_camera
from core.detector import BlockDetector
from core.robot import Robot
from core.teach import jog_loop


def capture_points(detector):
    """촬영 자세에서 블록 중심을 검출. Space: 확정 / r: 다시 / ESC: 취소"""
    cap = open_camera()
    pts = []
    print("Space: 현재 검출로 확정 / r: 다시 검출 / Enter: 이 점들로 진행 / ESC: 취소")
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                continue
            disp = frame.copy()
            for i, p in enumerate(pts):
                u, v = int(p["u"]), int(p["v"])
                cv2.circle(disp, (u, v), 6, (0, 0, 255), -1)
                cv2.putText(disp, f"{i + 1}:{p['color']}", (u + 8, v - 8),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
            cv2.imshow("calib", disp)
            key = cv2.waitKey(20) & 0xFF
            if key == ord(" ") or key == ord("r"):
                res, _ = detector.detect_stable(cap)
                pts = sorted(res, key=lambda d: (d["u"], d["v"]))
                print(f"{len(pts)}개 검출: " + ", ".join(
                    f"{i + 1}:{p['color']}" for i, p in enumerate(pts)))
            elif key == 13 and pts:
                return pts
            elif key == 27:
                return []
    finally:
        cap.release()
        cv2.destroyAllWindows()


def main():
    detector = BlockDetector()
    robot = Robot()
    px, world = [], []
    try:
        round_no = 1
        while True:
            print(f"\n===== 라운드 {round_no} =====")
            robot.go_named("look")
            pts = capture_points(detector)
            if not pts:
                break
            for i, p in enumerate(pts):
                print(f"\n{i + 1}/{len(pts)}번 블록 ({p['color']}): "
                      "그리퍼를 이 블록을 집는 위치로 맞추고 'ok'")
                pose = jog_loop(robot, finish_word="ok")
                if pose is None:
                    print("이 블록은 건너뜁니다.")
                    continue
                px.append((p["u"], p["v"]))
                world.append(pose)
                x, y, z, _ = pose
                robot.move(x, y, z + 40)  # 블록을 치지 않게 올림

            ans = input(f"\n현재 점 {len(px)}개. 블록 위치를 바꿔 한 라운드 더 할까요? (y/n): ")
            if ans.strip().lower() != "y":
                break
            x, y, z, _ = robot.pose()
            robot.move(x, y, z + 40)
            input("블록을 다른 위치로 옮긴 뒤 Enter (서로 붙지 않게)...")
            round_no += 1
        robot.go_named("look")
    finally:
        robot.close()

    if len(px) < 4:
        print("점이 4개 미만이라 계산할 수 없습니다. (8개 이상 권장)")
        return

    src = np.array(px, dtype=np.float32)
    dst = np.array([[w[0], w[1]] for w in world], dtype=np.float32)
    H, _ = cv2.findHomography(src, dst, 0)
    proj = cv2.perspectiveTransform(src.reshape(-1, 1, 2), H).reshape(-1, 2)
    err = np.linalg.norm(proj - dst, axis=1)

    print("\n── 결과 ──")
    for i, e in enumerate(err):
        print(f"  {i + 1}번 점 오차: {e:.1f} mm")
    print(f"평균 {err.mean():.1f} mm / 최대 {err.max():.1f} mm")

    pick_z = float(np.mean([w[2] for w in world]))
    config.save_json(config.CALIB_FILE, {
        "H": H.tolist(),
        "pick_z": pick_z,
        "pixels": src.tolist(),
        "robot_xy": dst.tolist(),
    })
    print(f"저장 완료: {config.CALIB_FILE}  (집기 높이 pick_z={pick_z:.1f})")


if __name__ == "__main__":
    main()
