"""그리퍼 회전 보정: 비스듬한 블록의 '면'을 잡도록 손목 회전의 방향(부호)과 오프셋을 맞춘다.

실행 (프로젝트 루트에서)
  python -m scripts.calibration.calibrate_grip

방법
  1) 블록을 일부러 비스듬하게(15° 이상, 서로 다른 각도로) 놓는다.
  2) 카메라 창에서 블록을 클릭하면 로봇이 그 블록 위 약 20mm 에서 멈춘다.
  3) 터미널에서 a / d 로 집게를 돌린다. '가장 잘 잡힌다고 생각하는 각도'(면이든 모서리든)로 맞춘 뒤
       ok : 그 각도를 기록        g : 그 각도로 실제로 집어서 들어 보고, 단단하면 기록
     (g 는 블록 방향이 바뀌므로 블록당 한 번만. 헐렁하면 기록하지 않으니 블록을 다시 놓고 다른 각도로 시도)
  4) 블록 각도를 바꿔 2~3개 반복하고 카메라 창에서 q → 알맞은 GRIP_ROT_SIGN / GRIP_ROT_OFFSET 이 계산된다.
     (카메라가 잰 각도와 '맞춘 각도'를 짝지어 방향과 오프셋을 구한다.)
  ※ 모든 블록에서 '같은 방식'(전부 면, 또는 전부 모서리)으로 맞춰야 계산이 일관된다.
  ※ 결과를 쓸 때는 config 의 GRIP_STYLE 을 "calibrated" 로 두면 오프셋이 그대로 쓰인다.
"""
import importlib
import math
import time

import cv2
import numpy as np


def _imp(name):
    """core 패키지(정리된 구조)를 먼저 찾고, 없으면 같은 폴더의 모듈(예전 구조)을 쓴다."""
    try:
        return importlib.import_module(f"core.{name}")
    except ModuleNotFoundError as e:
        if e.name not in ("core", f"core.{name}"):
            raise
        return importlib.import_module(name)


config = _imp("config")
_angle = _imp("angle")
_camera = _imp("camera")
block_pixel_angle, block_yaw_robot = _angle.block_pixel_angle, _angle.block_yaw_robot
open_camera, load_calib, pixel_to_robot = _camera.open_camera, _camera.load_calib, _camera.pixel_to_robot
BlockDetector = _imp("detector").BlockDetector
Robot = _imp("robot").Robot

HOVER_DZ = 20.0       # 집는 높이보다 이만큼 위에서 집게 방향을 확인 (mm)
MIN_YAW = 12.0        # 이보다 덜 기울어진 블록은 방향 판단에 도움이 안 됨 (도)
WIN = "grip rotation calibration (click a block, q: finish)"


def wrap90(a):
    """각도를 [-45, 45) 로 (정사각형 블록은 90° 마다 같은 모양)."""
    return (a + 45.0) % 90.0 - 45.0


def fit_sign_offset(samples, r0):
    """samples: [(카메라가 잰 yaw, 눈으로 맞춘 손목 R)].  R ≈ r0 + 부호*yaw + 오프셋 (90° 주기).
    반환: [(오차(RMS), 부호, 오프셋), ...]  가장 잘 맞는 것이 맨 앞."""
    out = []
    for s in (1.0, -1.0):
        vals = np.array([r - r0 - s * yaw for yaw, r in samples], dtype=float)
        ang = np.radians(vals * 4.0)                      # 90° 주기 → ×4 하면 360° 주기
        off = wrap90(math.degrees(math.atan2(np.sin(ang).mean(), np.cos(ang).mean())) / 4.0)
        res = np.array([wrap90(v - off) for v in vals])
        out.append((float(np.sqrt((res ** 2).mean())), s, float(off)))
    out.sort()
    return out


def choose_block(cap, det, H):
    """카메라 창에서 블록을 클릭해 고른다. q 를 누르면 None. 반환: (검출, yaw, 믿을 만한지)"""
    clicked = []

    def on_mouse(e, x, y, f, p):
        if e == cv2.EVENT_LBUTTONDOWN:
            clicked.append((x, y))

    cv2.namedWindow(WIN)
    cv2.setMouseCallback(WIN, on_mouse)
    print("\n카메라 창에서 각도를 잴 블록을 클릭하세요. (q: 끝내고 계산)")
    while True:
        ok, frame = cap.read()
        if not ok:
            continue
        disp = frame.copy()
        for d in det.detect(frame):
            yaw, reliable = block_yaw_robot(frame, d, H)
            info = block_pixel_angle(frame, d["box"])
            x1, y1, x2, y2 = map(int, d["box"])
            col = (0, 255, 0) if reliable else (0, 165, 255)
            cv2.rectangle(disp, (x1, y1), (x2, y2), col, 2)
            txt = f"{d['color']} {yaw:+.0f}{'' if reliable else ' ?'}"
            cv2.putText(disp, txt, (x1, max(y1 - 6, 12)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 2)
            if info:
                cv2.putText(disp, f"fill {info['fill']:.2f} asp {info['aspect']:.2f}", (x1, y2 + 14),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.4, col, 1)
        cv2.imshow(WIN, disp)
        key = cv2.waitKey(1) & 0xFF
        if key in (ord("q"), 27):
            cv2.destroyWindow(WIN)
            cv2.waitKey(1)
            return None
        if clicked:
            cu, cv_ = clicked.pop()
            clicked.clear()
            res, frame = det.detect_stable(cap)             # 여러 프레임으로 안정적으로 다시 측정
            if not res:
                print("  블록이 검출되지 않았습니다.")
                continue
            d = min(res, key=lambda d: (d["u"] - cu) ** 2 + (d["v"] - cv_) ** 2)
            yaw, reliable = block_yaw_robot(frame, d, H)
            if abs(yaw) < MIN_YAW:
                print(f"  {d['color']} 블록은 기울기가 {yaw:+.1f}° 로 작습니다. {MIN_YAW:.0f}° 이상 기울여 놓고 다시 클릭하세요.")
                continue
            if not reliable:
                print(f"  ⚠ {d['color']} 블록의 각도는 믿기 어렵다고 판단됩니다(주황색 ?). 그래도 진행합니다.")
            cv2.destroyWindow(WIN)
            cv2.waitKey(1)
            return d, yaw, reliable


HELP = ("  a: 집게를 한 칸 시계 반대(-)  d: 한 칸 시계(+)  숫자: 한 칸 크기(도) 변경\n"
        "  0: 처음 각도로  ok: 이 각도를 기록  g: 이 각도로 실제로 집어 보기(단단하면 기록)  skip: 건너뛰기")


def make_grip_test(robot, x, y, hover, pick_z, read=input):
    """현재 손목 각도로 실제로 집어서 들어 보는 함수를 만든다. 단단히 잡히면 True."""
    def test(r):
        print("  실제로 집어서 들어 봅니다. 블록 주변을 비워 두세요.")
        slow = getattr(config, "SLOW_SPEED", 30)
        lift = getattr(config, "LIFT_SPEED", 30)
        try:
            robot.set_speed(slow, slow)
            robot.move(x, y, pick_z, r)                       # 천천히 내려감
            robot.grip_close()
            time.sleep(getattr(config, "GRIP_HOLD", 0.5))
            robot.set_speed(lift, lift)
            robot.move(x, y, pick_z + 30, r)                  # 천천히 30mm 들어 올림
            time.sleep(1.5)
            held = read("  블록이 단단히 잡혀 있나요? (y=단단함 / n=헐렁하거나 빠짐): ").strip().lower().startswith("y")
            if held:
                robot.move(x, y, pick_z, r)                   # 단단했으면 제자리에 내려놓음
            robot.grip_open()
        finally:
            robot.set_speed(config.MOVE_SPEED, config.MOVE_ACCEL)
        robot.move(x, y, hover, r)
        if held:
            print("  → 단단함: 이 각도를 기록합니다.")
        else:
            print("  → 헐거워서 기록하지 않습니다. 블록을 다시 놓고 다른 각도로 시도하세요.")
        return held
    return test


def rotate_to_align(robot, x, y, z, r0, read=input, grip_test=None):
    """손으로 집게를 돌려 가장 잘 잡힐 각도에 맞춘다. 맞춘 손목 R, 건너뛰거나 헐거우면 None."""
    r, step = r0, 5.0
    print(HELP)
    while True:
        cmd = read(f"[손목 R={r:.1f}°  한 칸 {step:g}°] > ").strip().lower()
        if cmd in ("ok", "o"):
            return r
        if cmd in ("skip", "s"):
            return None
        if cmd == "g":
            if grip_test is None:
                print("  집어 보기를 쓸 수 없습니다.")
                continue
            return r if grip_test(r) else None
        if cmd in ("a", "d"):
            new = r + (step if cmd == "d" else -step)
        elif cmd == "0":
            new = r0
        else:
            try:
                step = float(cmd)
            except ValueError:
                print(HELP)
            continue
        ok, why = robot.reachable(x, y, z, new)
        if not ok:
            print("  이 각도는 로봇이 돌 수 없습니다:", why)
            continue
        robot.move(x, y, z, new)
        r = new


def main():
    calib = load_calib()
    H, pick_z = calib["H"], calib["pick_z"]
    det = BlockDetector()
    robot = Robot()
    cap = open_camera()
    samples = []
    try:
        robot.go_named("look")
        r0 = robot.r
        print(f"처음 손목 각도 R0 = {r0:.1f}°   현재 설정: GRIP_ROT_SIGN={getattr(config, 'GRIP_ROT_SIGN', 1.0)}, "
              f"GRIP_ROT_OFFSET={getattr(config, 'GRIP_ROT_OFFSET', 0.0)}")
        while True:
            sel = choose_block(cap, det, H)
            if sel is None:
                break
            d, yaw, _reliable = sel
            x, y = pixel_to_robot(H, d["u"], d["v"])
            hover, safe = pick_z + HOVER_DZ, pick_z + 60
            robot.grip_open()
            try:
                robot.travel(x, y, hover, safe, r=r0)
            except ValueError as e:
                print("이동 거부:", e)
                robot.go_named("look")
                continue
            print(f"\n{d['color']} 블록 위 (카메라가 잰 각도 yaw={yaw:+.1f}°, 위치 {x:.0f},{y:.0f}).")
            print("위에서 보고, 가장 잘 잡힌다고 생각하는 각도(면 또는 모서리)로 집게를 돌리세요.")
            r_found = rotate_to_align(robot, x, y, hover, r0,
                                      grip_test=make_grip_test(robot, x, y, hover, pick_z))
            if r_found is not None:
                samples.append((yaw, r_found))
                print(f"  기록 {len(samples)}: yaw {yaw:+.1f}° → 손목 R {r_found:.1f}° (처음 대비 {r_found - r0:+.1f}°)")
            robot.go_named("look")
            for _ in range(5):
                cap.grab()
            print("블록을 다른 각도(앞과 15° 이상 차이)로 돌려 놓고 계속하세요. 끝내려면 카메라 창에서 q.")
    except RuntimeError as e:
        print("\n[오류]", e)
    finally:
        try:
            robot.go_named("look")
        except Exception:
            pass
        try:
            robot.close()
        except Exception as e:
            print("연결 종료 중 오류(무시해도 됨):", e)
        cap.release()
        cv2.destroyAllWindows()

    if len(samples) < 2:
        print("\n기록이 2개 이상 있어야 계산할 수 있습니다. 서로 다른 각도로 다시 해 주세요.")
        return
    ranked = fit_sign_offset(samples, r0)
    best, other = ranked[0], ranked[1]
    print("\n══════ 결과 ══════")
    for yaw, r in samples:
        print(f"  yaw {yaw:+6.1f}° → 맞춘 R {r - r0:+6.1f}° (처음 대비)")
    print(f"  부호 {best[1]:+.0f}: 오차 {best[0]:.1f}°   |   부호 {other[1]:+.0f}: 오차 {other[0]:.1f}°")
    if other[0] - best[0] < 4.0:
        print("  ⚠ 두 방향의 차이가 작아 구분이 어렵습니다. 더 다른 각도(예: +30° 와 -25°)로 한 번 더 해 보세요.")
    if best[0] > 8.0:
        print("  ⚠ 오차가 큽니다. 카메라 각도 인식이나 눈으로 맞춘 각도가 일관되지 않습니다.")
    print("\ncore/config.py 에 다음 세 줄을 넣으세요:")
    print(f"GRIP_ROT_SIGN = {best[1]:.1f}")
    print(f"GRIP_ROT_OFFSET = {best[2]:.1f}")
    print('GRIP_STYLE = "calibrated"      # 위 오프셋을 그대로 사용 ("corner" 는 오프셋에 45°를 또 더하므로 쓰지 말 것)')


if __name__ == "__main__":
    main()