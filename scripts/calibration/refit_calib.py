"""캘리브레이션 점 점검·정리 도구. (로봇·카메라 필요 없음, data/calib.json 만 사용)

  python -m scripts.calibration.refit_calib              점마다 오차 확인
  python -m scripts.calibration.refit_calib --drop 3 7   3번·7번 점을 빼고 다시 계산해 저장 (기존 파일은 백업)

두 가지 오차를 보여 준다.
  - 맞춤 오차   : 그 점까지 넣고 계산한 변환으로 잰 오차 (calibrate.py 가 출력하는 값, 실제보다 작게 나옴)
  - 검증 오차   : 그 점만 '빼고' 계산한 변환으로 그 점을 예측했을 때의 오차
                  → 처음 보는 블록을 집을 때 실제로 생길 오차에 가깝다.
"""
import argparse
import importlib
import os
import shutil
import time

import cv2
import numpy as np


def _imp(name):
    try:
        return importlib.import_module(f"core.{name}")
    except ModuleNotFoundError as e:
        if e.name not in ("core", f"core.{name}"):
            raise
        return importlib.import_module(name)


config = _imp("config")


def fit(src, dst):
    H, _ = cv2.findHomography(src, dst, 0)
    return H


def project(H, pts):
    return cv2.perspectiveTransform(pts.reshape(-1, 1, 2).astype(np.float32), H).reshape(-1, 2)


def analyze(src, dst):
    n = len(src)
    H = fit(src, dst)
    fit_err = np.linalg.norm(project(H, src) - dst, axis=1)
    loo = np.full(n, np.nan)
    if n >= 5:                                  # 하나 빼도 4개 이상 남아야 계산 가능
        for i in range(n):
            keep = np.arange(n) != i
            Hi = fit(src[keep], dst[keep])
            loo[i] = np.linalg.norm(project(Hi, src[i:i + 1])[0] - dst[i])
    return H, fit_err, loo


def report(src, dst, fit_err, loo, frame_wh):
    n = len(src)
    med = np.nanmedian(loo) if n >= 5 else np.nan
    bad = []
    print(f"\n점 {n}개")
    print("  번호   화면(px)        로봇(mm)         맞춤오차  검증오차")
    for i in range(n):
        flag = ""
        if n >= 5 and (loo[i] > 3.0 and loo[i] > 2.5 * med):
            flag = "  ← 의심"
            bad.append(i + 1)
        print(f"  {i + 1:3d}  ({src[i, 0]:5.0f},{src[i, 1]:5.0f})  ({dst[i, 0]:6.1f},{dst[i, 1]:6.1f})"
              f"   {fit_err[i]:5.1f}mm   {loo[i]:5.1f}mm{flag}")
    print(f"\n맞춤 오차: 평균 {fit_err.mean():.1f} / 최대 {fit_err.max():.1f} mm")
    if n >= 5:
        print(f"검증 오차: 평균 {np.nanmean(loo):.1f} / 중앙 {med:.1f} / 최대 {np.nanmax(loo):.1f} mm  ← 실제 정확도에 가까움")
    else:
        print("검증 오차: 점이 5개 이상이어야 계산됩니다.")

    w, h = frame_wh                             # 점들이 화면을 얼마나 넓게 덮는지
    cov_x = (src[:, 0].max() - src[:, 0].min()) / w
    cov_y = (src[:, 1].max() - src[:, 1].min()) / h
    print(f"화면 덮는 범위: 가로 {cov_x:.0%}, 세로 {cov_y:.0%}", end="")
    print("  ← 60% 미만이면 화면 가장자리 블록에서 오차가 커질 수 있음" if min(cov_x, cov_y) < 0.6 else "")
    if bad:
        print(f"\n의심되는 점: {bad}  → 빼고 다시 계산하려면:  --drop {' '.join(map(str, bad))}")
    return bad


def save_map(path, src, dst, H, loo, frame_wh):
    """점 위치와 오차 방향(10배 확대)을 그린 그림."""
    w, h = frame_wh
    img = np.full((h, w, 3), 255, np.uint8)
    pred = project(H, src)
    for i, (u, v) in enumerate(src):
        e = pred[i] - dst[i]                     # 로봇 좌표 오차 → 화면에서 방향만 대략 표시
        cv2.circle(img, (int(u), int(v)), 6, (0, 0, 255) if loo[i] > 3 else (0, 150, 0), -1)
        cv2.arrowedLine(img, (int(u), int(v)), (int(u + e[1] * -10), int(v + e[0] * -10)), (255, 0, 0), 2)
        cv2.putText(img, f"{i + 1}:{loo[i]:.1f}", (int(u) + 8, int(v) - 8),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1)
    cv2.imwrite(path, img)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--drop", type=int, nargs="+", help="뺄 점 번호 (1부터)")
    args = ap.parse_args()

    data = config.load_json(config.CALIB_FILE)
    if not data or "pixels" not in data or "robot_xy" not in data:
        raise SystemExit("calib.json 에 점 기록(pixels, robot_xy)이 없습니다. calibrate 를 다시 실행하세요.")
    src = np.array(data["pixels"], dtype=np.float32)
    dst = np.array(data["robot_xy"], dtype=np.float32)
    wh = (getattr(config, "FRAME_W", 640), getattr(config, "FRAME_H", 480))
    print(f"파일: {config.CALIB_FILE}   집기 높이 pick_z = {data.get('pick_z', float('nan')):.1f}")

    H, fit_err, loo = analyze(src, dst)
    report(src, dst, fit_err, loo, wh)
    map_path = os.path.join(config.DATA_DIR, "calib_points.png")
    save_map(map_path, src, dst, H, loo, wh)
    print(f"점 위치·오차 그림: {map_path}  (초록: 정상, 빨강: 검증오차 3mm 초과)")

    if not args.drop:
        return
    idx = sorted({i for i in args.drop if 1 <= i <= len(src)})
    keep = np.array([i + 1 not in idx for i in range(len(src))])
    if keep.sum() < 4:
        raise SystemExit("4개 이상 남아야 합니다.")
    print(f"\n===== {idx} 번 점을 빼고 다시 계산 =====")
    src2, dst2 = src[keep], dst[keep]
    H2, fit2, loo2 = analyze(src2, dst2)
    report(src2, dst2, fit2, loo2, wh)
    if input("\n이 결과로 calib.json 을 바꿀까요? (y/n): ").strip().lower() != "y":
        print("바꾸지 않았습니다.")
        return
    backup = config.CALIB_FILE.replace(".json", f"_backup_{time.strftime('%Y%m%d_%H%M%S')}.json")
    shutil.copy(config.CALIB_FILE, backup)
    data.update({"H": H2.tolist(), "pixels": src2.tolist(), "robot_xy": dst2.tolist()})
    config.save_json(config.CALIB_FILE, data)
    print(f"저장했습니다. (이전 파일 백업: {backup})")


if __name__ == "__main__":
    main()