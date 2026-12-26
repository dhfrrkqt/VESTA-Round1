"""재부팅 후 캘리브레이션 빠른 보정 도구.

블록 3개를 서로 멀리 놓고, 로봇이 '현재 캘리브레이션이 예측한 위치' 위로 갑니다.
실제 블록 중앙으로 조그해서 ok 를 입력하면, 예측↔실제 차이를 분석해
  - 차이가 작음           → 보정 불필요
  - 모두 같은 방향/크기    → 평행이동 보정
  - 위치마다 다름(회전 등) → 회전+이동 보정
  - 그래도 잔차가 큼       → 전체 재캘리브레이션 권장
을 판단하고, 저장하면 data/calib.json 을 백업한 뒤 H 를 보정합니다.

실행:  python -m scripts.calibration.fix_offset --check   (저장 없이 확인만)
       python -m scripts.calibration.fix_offset           (확인 후 저장)
"""
import argparse
import math
import shutil
import time

import cv2
import numpy as np

from core import config
from core.camera import open_camera, pixel_to_robot
from core.detector import BlockDetector
from core.robot import Robot
from core.teach import jog_loop

OK_MM = 1.5          # 이 이하면 보정 불필요
TRANSLATE_RMS = 2.0  # 평행이동 후 잔차가 이 이하면 평행이동만
RIGID_RMS = 2.5      # 회전+이동 후 잔차가 이 이하면 사용


def translate_fit(pred, true):
    t = (true - pred).mean(axis=0)
    M = np.array([[1, 0, t[0]], [0, 1, t[1]], [0, 0, 1.0]])
    return M


def rigid_fit(pred, true):
    """Kabsch: true ≈ R·pred + t"""
    pc, tc = pred.mean(axis=0), true.mean(axis=0)
    Hm = (pred - pc).T @ (true - tc)
    U, _, Vt = np.linalg.svd(Hm)
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    R = Vt.T @ np.diag([1, d]) @ U.T
    t = tc - R @ pc
    M = np.eye(3)
    M[:2, :2], M[:2, 2] = R, t
    return M


def apply_M(M, pts):
    p = np.c_[pts, np.ones(len(pts))] @ M.T
    return p[:, :2]


def rms(a, b):
    return float(np.sqrt(((a - b) ** 2).sum(axis=1).mean()))


def decide(pred, true):
    raw = rms(pred, true)
    if raw <= OK_MM:
        return "none", np.eye(3), raw
    Mt = translate_fit(pred, true)
    rt = rms(apply_M(Mt, pred), true)
    if rt <= TRANSLATE_RMS:
        return "translate", Mt, rt
    Mr = rigid_fit(pred, true)
    rr = rms(apply_M(Mr, pred), true)
    if rr <= RIGID_RMS:
        return "rigid", Mr, rr
    return "full", Mr, rr


def pick_blocks(dets, n=3):
    """서로 가장 멀리 떨어진 블록 n개 (픽셀 기준 탐욕 선택)."""
    pts = [(d["u"], d["v"]) for d in dets]
    chosen = [int(np.argmin([p[0] for p in pts]))]
    while len(chosen) < min(n, len(dets)):
        best = max((i for i in range(len(dets)) if i not in chosen),
                   key=lambda i: min(math.dist(pts[i], pts[j]) for j in chosen))
        chosen.append(best)
    return [dets[i] for i in chosen]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true", help="저장하지 않고 분석만")
    args = ap.parse_args()

    raw = config.load_json(config.CALIB_FILE, None)
    if not raw:
        print("calib.json 이 없습니다. 먼저 scripts.calibration.calibrate 를 실행하세요.")
        return
    H = np.array(raw["H"], dtype=float)
    pick_z = float(raw["pick_z"])

    robot = Robot()
    cap = None
    try:
        robot.go_named("look")
        cap = open_camera()
        res, frame = BlockDetector().detect_stable(cap)
        if len(res) < 3:
            print(f"블록이 {len(res)}개만 보입니다. 서로 멀리 3개 이상 놓고 다시 실행하세요.")
            return
        sel = pick_blocks(res, 3)

        pred, true = [], []
        for i, d in enumerate(sel, 1):
            x, y = pixel_to_robot(H, d["u"], d["v"])
            print(f"\n[{i}/{len(sel)}] {d['color']} 블록 — 예측 위치 ({x:.1f}, {y:.1f}) 위로 이동")
            try:
                robot.travel(x, y, pick_z + 35, pick_z + 60)
            except ValueError as e:
                print("이동 거부:", e, "→ 이 블록은 건너뜁니다.")
                continue
            print("그리퍼 중앙이 블록 중앙(위)에 오도록 조그한 뒤 'ok' (건너뛰기: x)")
            p = jog_loop(robot, "ok")
            if p is None:
                continue
            pred.append((x, y))
            true.append((p[0], p[1]))
            print(f"  차이: dx={p[0]-x:+.1f}  dy={p[1]-y:+.1f} mm")

        if len(pred) < 2:
            print("측정 점이 부족합니다 (최소 2개, 권장 3개).")
            return
        pred, true = np.array(pred), np.array(true)

        mode, M, resid = decide(pred, true)
        print("\n──────── 결과 ────────")
        for (px, py), (tx, ty) in zip(pred, true):
            print(f" 예측 ({px:6.1f},{py:6.1f}) → 실제 ({tx:6.1f},{ty:6.1f})  "
                  f"차 {math.hypot(tx-px, ty-py):.1f} mm")
        print(f" 현재 RMS 오차: {rms(pred, true):.2f} mm")
        msg = {
            "none": "보정 불필요 — 그대로 사용하세요.",
            "translate": "전체가 같은 방향으로 밀려 있음 → 평행이동 보정 가능.",
            "rigid": "회전+이동 보정 가능 (카메라/좌표 기준이 약간 틀어짐).",
            "full": "위치마다 편차가 달라 간단 보정 불가 → 전체 재캘리브레이션 권장:\n"
                    "   python -m scripts.calibration.calibrate",
        }[mode]
        print(f" 판정: {mode} — {msg}")
        if mode != "none":
            print(f" 보정 후 예상 RMS: {resid:.2f} mm")

        if args.check or mode in ("none", "full"):
            return
        if input("calib.json 에 보정을 저장할까요? (y/N) ").strip().lower() != "y":
            print("저장하지 않았습니다.")
            return
        bak = f"{config.CALIB_FILE}.bak_{time.strftime('%Y%m%d_%H%M%S')}"
        shutil.copy(config.CALIB_FILE, bak)
        raw["H"] = (M @ H).tolist()
        if "robot_xy" in raw:
            raw["robot_xy"] = apply_M(M, np.array(raw["robot_xy"], dtype=float)).tolist()
        config.save_json(config.CALIB_FILE, raw)
        print(f"저장 완료. 백업: {bak}")
        print("확인: python -m scripts.calibration.verify_calib")
    finally:
        try:
            robot.go_named("look")
        except Exception:
            pass
        robot.close()
        if cap is not None:
            cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
