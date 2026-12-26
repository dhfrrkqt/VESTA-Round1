"""카메라 열기와 픽셀 → 로봇 좌표 변환."""
import glob
import os

import cv2
import numpy as np

from core import config


def find_camera_index():
    """장치 이름(CAMERA_NAME)으로 카메라 번호를 찾음. 재부팅·재연결로 번호가 바뀌어도 대응."""
    key = getattr(config, "CAMERA_NAME", "HJ_CAMERA")
    found = []
    for p in glob.glob("/sys/class/video4linux/video*"):
        try:
            with open(os.path.join(p, "name")) as f:
                name = f.read().strip()
            with open(os.path.join(p, "index")) as f:
                idx = int(f.read().strip())
        except Exception:
            continue
        if key in name and idx == 0:      # 같은 카메라의 여러 노드 중 영상용(0번)만
            found.append(int(os.path.basename(p)[5:]))
    return sorted(found)[0] if found else None


def open_camera():
    candidates = []
    auto = find_camera_index()
    if auto is not None:
        candidates.append(auto)
    if config.CAMERA_INDEX not in candidates:
        candidates.append(config.CAMERA_INDEX)

    for idx in candidates:
        cap = cv2.VideoCapture(idx, cv2.CAP_V4L2)
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, config.FRAME_W)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, config.FRAME_H)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)     # 오래된 프레임이 쌓이지 않게
        if cap.isOpened() and cap.read()[0]:
            for _ in range(5):  # 첫 몇 프레임은 어두우니 버림
                cap.read()
            return cap
        cap.release()

    raise RuntimeError(
        f"카메라를 열 수 없습니다 (시도한 번호: {candidates}). "
        "다른 프로그램이 카메라를 쓰고 있지 않은지(fuser -v /dev/video*), "
        "USB가 연결돼 있는지 확인하세요.")


def load_calib():
    data = config.load_json(config.CALIB_FILE)
    if data is None:
        raise RuntimeError("캘리브레이션 파일이 없습니다. calibrate.py를 먼저 실행하세요.")
    data["H"] = np.array(data["H"], dtype=np.float64)
    return data


def pixel_to_robot(H, u, v):
    p = np.array([[[u, v]]], dtype=np.float32)
    x, y = cv2.perspectiveTransform(p, H)[0][0]
    return float(x), float(y)


def robot_to_pixel(H, x, y):
    """로봇 좌표(mm) → 화면 픽셀. (탑 자리가 화면 어디에 보이는지 계산할 때 사용)"""
    p = np.array([[[x, y]]], dtype=np.float32)
    u, v = cv2.perspectiveTransform(p, np.linalg.inv(H))[0][0]
    return float(u), float(v)