"""YOLO 블록 검출 모듈.

detect()        : 한 프레임 검출
detect_stable() : 여러 프레임 다수결로 색을 확정 (오인식 감점 방지용)
"""
import time
from collections import Counter

import numpy as np
from ultralytics import YOLO

from core import config


class BlockDetector:
    def __init__(self, model_path=config.MODEL_PATH):
        self.model = YOLO(model_path)
        self.names = self.model.names

    def _in_roi(self, u, v):
        if not config.SUPPLY_ROI:
            return True
        x1, y1, x2, y2 = config.SUPPLY_ROI
        return x1 <= u <= x2 and y1 <= v <= y2

    def detect(self, frame):
        r = self.model(frame, conf=config.CONF_THRES, verbose=False)[0]
        out = []
        for box, conf, cls in zip(r.boxes.xyxy.tolist(),
                                  r.boxes.conf.tolist(),
                                  r.boxes.cls.tolist()):
            x1, y1, x2, y2 = box
            u, v = (x1 + x2) / 2, (y1 + y2) / 2
            if not self._in_roi(u, v):
                continue
            out.append({"color": self.names[int(cls)], "conf": conf,
                        "u": u, "v": v, "box": (x1, y1, x2, y2)})
        return out

    def detect_stable(self, cap, n=config.VOTE_FRAMES, match_px=25):
        """n장 연속 검출 → 위치별로 묶어 다수결. (결과 리스트, 마지막 프레임) 반환."""
        # 팔이 움직이는 동안 쌓인 오래된 프레임과, 도착 직후 노출이 흔들리는 프레임을 버림
        settle = getattr(config, "CAM_SETTLE", 0.4)
        t_end = time.time() + settle
        n_flush = 0
        while time.time() < t_end or n_flush < 5:
            cap.grab()
            n_flush += 1

        tracks, frame = [], None
        for _ in range(n):
            ok, f = cap.read()
            if not ok:
                continue
            frame = f
            for d in self.detect(f):
                for t in tracks:
                    if np.hypot(t["u"][-1] - d["u"], t["v"][-1] - d["v"]) < match_px:
                        t["u"].append(d["u"]); t["v"].append(d["v"])
                        t["colors"].append(d["color"]); t["confs"].append(d["conf"])
                        t["boxes"].append(d["box"])
                        break
                else:
                    tracks.append({"u": [d["u"]], "v": [d["v"]],
                                   "colors": [d["color"]], "confs": [d["conf"]],
                                   "boxes": [d["box"]]})

        results = []
        for t in tracks:
            hits = len(t["colors"])
            if hits < (n + 1) // 2:          # 절반 이상 프레임에서 보인 것만 인정
                continue
            color, cnt = Counter(t["colors"]).most_common(1)[0]
            results.append({
                "color": color,
                "agree": cnt / hits,          # 색 판정 일치율 (1.0 = 전부 같은 색)
                "conf": float(np.mean(t["confs"])),
                "u": float(np.median(t["u"])),
                "v": float(np.median(t["v"])),
                "box": tuple(np.median(np.array(t["boxes"]), axis=0).tolist()),
            })
        results.sort(key=lambda d: -d["conf"])
        return results, frame