"""블록의 기울어진 각도(yaw) 계산.

YOLO 박스는 항상 수평/수직이라 각도를 모릅니다. 박스 안에서 해당 블록의 색만 분리해
회전 사각형(minAreaRect)을 구하고, 호모그래피로 로봇 좌표계 각도로 바꿉니다.
반환값: -45 ~ +45 도 (정사각형 블록은 90도 대칭이라 이 범위면 충분)
"""
import cv2
import numpy as np

from core import config


def _wrap90(a):
    """각도를 [-45, 45) 범위로."""
    return (a + 45.0) % 90.0 - 45.0


def block_pixel_angle(frame, box, hue_tol=10, min_sat=60, min_val=40):
    """박스 안 블록의 화면상 각도(도, 화면 x축 기준)와 부가정보. 실패 시 None."""
    x1, y1, x2, y2 = [int(round(v)) for v in box]
    h, w = frame.shape[:2]
    x1, y1, x2, y2 = max(x1, 0), max(y1, 0), min(x2, w), min(y2, h)
    crop = frame[y1:y2, x1:x2]
    if crop.size == 0:
        return None

    hsv = cv2.cvtColor(cv2.GaussianBlur(crop, (5, 5), 0), cv2.COLOR_BGR2HSV)
    ch, cw = hsv.shape[:2]

    # 박스 중앙부(40%)에서 이 블록의 대표 색조를 구함 → 옆 블록과 분리
    cy0, cy1 = int(ch * 0.3), int(ch * 0.7)
    cx0, cx1 = int(cw * 0.3), int(cw * 0.7)
    center = hsv[cy0:cy1, cx0:cx1].reshape(-1, 3)
    center = center[(center[:, 1] > min_sat) & (center[:, 2] > min_val)]
    if len(center) < 20:
        return None
    # 색조는 원형(0과 179가 이웃)이라 사인/코사인 평균으로 대표값 계산
    ang = center[:, 0].astype(np.float32) * 2.0 * np.pi / 180.0
    hue0 = (np.degrees(np.arctan2(np.sin(ang).mean(), np.cos(ang).mean())) / 2.0) % 180.0

    hue = hsv[:, :, 0].astype(np.float32)
    dh = np.abs(hue - hue0)
    dh = np.minimum(dh, 180.0 - dh)
    mask = ((dh <= hue_tol) & (hsv[:, :, 1] > min_sat) & (hsv[:, :, 2] > min_val)).astype(np.uint8) * 255
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))

    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not cnts:
        return None
    cnt = max(cnts, key=cv2.contourArea)
    area = cv2.contourArea(cnt)
    if area < 150:
        return None

    (rcx, rcy), (rw, rh), rang = cv2.minAreaRect(cnt)
    if min(rw, rh) < 1:
        return None
    aspect = max(rw, rh) / min(rw, rh)
    fill = area / (rw * rh)          # 사각형을 얼마나 채우는지 (1에 가까울수록 깨끗한 정사각형)
    return {"angle": rang, "aspect": aspect, "fill": fill, "center": (rcx + x1, rcy + y1)}


def block_yaw_robot(frame, det, H, max_aspect=1.4, min_fill=0.80):
    """블록 방향을 로봇 좌표계 yaw(도, -45~45)로. 믿을 수 없으면 (0.0, False)."""
    info = block_pixel_angle(frame, det["box"])
    if info is None:
        return 0.0, False

    a = np.radians(info["angle"])
    u, v = det["u"], det["v"]
    # 블록 한 변의 방향을 화면에서 두 점으로 잡고, 로봇 좌표로 옮겨 각도 계산
    pts = np.array([[[u, v]], [[u + 30 * np.cos(a), v + 30 * np.sin(a)]]], dtype=np.float32)
    (x0, y0), (x1, y1) = cv2.perspectiveTransform(pts, H).reshape(2, 2)
    yaw = _wrap90(float(np.degrees(np.arctan2(y1 - y0, x1 - x0))))

    reliable = info["aspect"] <= max_aspect and info["fill"] >= min_fill
    return yaw, reliable
