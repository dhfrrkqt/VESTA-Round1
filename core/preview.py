"""실행 전 확인 창.

로봇 카메라 화면에 블록마다 색 이름과 '불량(쌓을 순서) / 정상(그대로 둠)'을 표시하고,
사용자가 화면을 보고 맞으면 창에서 Enter 를 눌러 시작한다.
  Enter(또는 Space) : 시작     ESC / q : 취소
"""
import subprocess

import cv2
import numpy as np

from core.camera import pixel_to_robot

try:
    from PIL import Image, ImageDraw, ImageFont
except Exception:      # Pillow 가 없으면 영어로 표시
    Image = ImageDraw = ImageFont = None

RED = (0, 0, 255)         # 불량
GREEN = (0, 200, 0)       # 정상
ORANGE = (0, 140, 255)    # 경고(닿지 않음)
WHITE = (255, 255, 255)
YELLOW = (0, 255, 255)


def find_korean_font():
    """한글이 나오는 글꼴 파일을 찾음. 없으면 None (그러면 영어로 표시)."""
    if ImageFont is None:
        return None
    try:
        out = subprocess.run(["fc-list", ":lang=ko", "file"], capture_output=True,
                             text=True, timeout=5).stdout
    except Exception:
        return None
    files = [l.split(":")[0].strip() for l in out.splitlines() if l.strip()]
    files = [f for f in files if f.lower().endswith((".ttf", ".otf", ".ttc"))]
    if not files:
        return None

    def rank(f):
        n = f.lower()
        return (0 if "nanumgothic" in n or "sanscjk-regular" in n else
                1 if "gothic" in n or "sans" in n else 2, 1 if "bold" in n else 0, len(n))
    return sorted(files, key=rank)[0]


class TextRenderer:
    def __init__(self):
        self.path = find_korean_font()
        self.korean = self.path is not None
        self._fonts = {}

    def T(self, ko, en):
        return ko if self.korean else en

    def _font(self, size):
        if size not in self._fonts:
            self._fonts[size] = ImageFont.truetype(self.path, size)
        return self._fonts[size]

    def width(self, text, size):
        if self.korean:
            return int(self._font(size).getlength(text))
        return cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, size / 28.0, 2)[0][0]

    def draw(self, img, items):
        """items: (text, (x, y 왼쪽위), color_bgr, size, bg_bgr 또는 None)"""
        for text, (x, y), _c, size, bg in items:      # 배경 상자
            if bg is not None:
                w = self.width(text, size)
                cv2.rectangle(img, (x - 3, y - 2), (x + w + 3, y + size + 4), bg, -1)
        if self.korean:
            pil = Image.fromarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
            dr = ImageDraw.Draw(pil)
            for text, (x, y), c, size, _bg in items:
                dr.text((x, y), text, font=self._font(size), fill=(c[2], c[1], c[0]))
            img[:] = cv2.cvtColor(np.array(pil), cv2.COLOR_RGB2BGR)
        else:
            for text, (x, y), c, size, _bg in items:
                cv2.putText(img, text, (x, y + size), cv2.FONT_HERSHEY_SIMPLEX,
                            size / 28.0, c, 2)


HEAD_H, FOOT_H = 82, 30      # 화면 위/아래에 따로 붙이는 안내 영역 (카메라 화면을 가리지 않음)


def render_preview(frame, dets, tr, H, pick_z, robot, defective, ordered, all_colors):
    """확인 화면 한 장을 그려서 돌려준다. (창 없이도 호출 가능)
    안내 글씨는 카메라 화면 위·아래의 별도 영역에 표시해서 블록을 가리지 않는다."""
    fh, fw = frame.shape[:2]
    oy = HEAD_H
    img = np.full((HEAD_H + fh + FOOT_H, fw, 3), 28, np.uint8)
    img[oy:oy + fh] = frame
    items = []
    seen, far = set(), []
    n_def = n_norm = 0

    def add_label(label, x, y1, bg, conf):
        """색 이름 한 줄 + 그 밑에 신뢰도 한 줄. 안내 영역 안으로 넘어가지 않게 위치를 제한."""
        top = max(y1 - 40, oy)
        items.append((label, (x, top), WHITE, 16, bg))
        items.append((tr.T(f"신뢰도 {conf:.2f}", f"conf {conf:.2f}"), (x, top + 20), WHITE, 14, bg))

    for d in dets:
        c = d["color"]
        seen.add(c)
        x1, y1, x2, y2 = map(int, d["box"])
        y1, y2 = y1 + oy, y2 + oy                     # 카메라 화면 영역 기준 좌표
        if c in defective:
            n_def += 1
            x, y = pixel_to_robot(H, d["u"], d["v"])
            reach, _ = robot.reachable(x, y, pick_z)
            color = ORANGE if not reach else RED
            cv2.rectangle(img, (x1, y1), (x2, y2), color, 3)
            if ordered:                               # 쌓을 순서 번호를 큰 원으로
                cv2.circle(img, (x1 + 2, y1 + 2), 14, color, -1)
                cv2.putText(img, str(defective.index(c) + 1), (x1 - 6, y1 + 9),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, WHITE, 2)
            label = f"{tr.T('불량', 'DEFECT')} {c}"
            if not reach:
                label += tr.T(" (닿지 않음)", " (OUT OF REACH)")
                far.append(c)
            add_label(label, x1 + 18, y1, color, d["conf"])
        else:
            n_norm += 1
            cv2.rectangle(img, (x1, y1), (x2, y2), GREEN, 2)
            add_label(f"{tr.T('정상', 'NORMAL')} {c}", x1 + 2, y1, GREEN, d["conf"])

    # 위쪽 안내 영역
    normal_colors = [n for n in all_colors if n not in defective]
    if ordered:
        l2 = tr.T("불량(쌓을 순서): ", "DEFECT (stack order): ") + " > ".join(defective)
    else:
        l2 = tr.T("불량(순서 무관): ", "DEFECT (any order): ") + ", ".join(defective)
    l3 = tr.T("정상(그대로 둠): ", "NORMAL (leave): ") + (", ".join(normal_colors) or tr.T("없음", "none"))
    counts = tr.T(f"인식 {len(dets)} · 불량 {n_def} · 정상 {n_norm}",
                  f"{len(dets)} found/{n_def} defect/{n_norm} normal")
    start_txt = tr.T("Enter: 시작     ESC: 취소", "ENTER: start   ESC: cancel")
    cx = 8 + tr.width(start_txt, 20) + 24
    items += [(start_txt, (8, 4), YELLOW, 20, None),
              (counts, (cx, 8), WHITE, 16, None) if cx + tr.width(counts, 16) <= fw - 4
              else (counts, (8, 30 + 22 * 2), WHITE, 16, None),
              (l2, (8, 32), (80, 80, 255), 16, None),
              (l3, (8, 54), (120, 230, 120), 16, None)]

    # 아래쪽 안내 영역: 경고가 있으면 경고, 없으면 확인 안내
    missing = [c for c in defective if c not in seen]
    warn = []
    if missing:
        warn.append(tr.T("안 보이는 불량 색: ", "NOT VISIBLE: ") + ", ".join(missing))
    if far:
        warn.append(tr.T("닿지 않는 블록: ", "OUT OF REACH: ") + ", ".join(far))
    bottom = " / ".join(warn) if warn else tr.T("맞으면 Enter 를 누르세요", "looks OK? press ENTER")
    items.append((bottom, (8, HEAD_H + fh + 5), ORANGE if warn else (120, 230, 120), 16, None))

    tr.draw(img, items)
    return img


def preview_and_confirm(cap, detector, H, pick_z, robot, defective, ordered):
    """확인 창을 띄우고 Enter 로 시작하면 True, ESC/q 로 취소하면 False.
    창 크기: 모서리를 끌어서 조절하거나, + / - 키로 키우고 줄일 수 있다."""
    all_colors = list(detector.names.values())
    tr = TextRenderer()
    win = "Mission preview - ENTER: start / ESC: cancel"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)    # 크기 조절 가능
    print("\n확인 창이 떴습니다. 화면에서 색과 불량/정상 표시가 맞는지 보고,"
          "\n맞으면 창을 한 번 클릭한 뒤 Enter 를 누르세요. (취소: ESC)"
          "\n창 크기: 모서리를 끌거나, + / - 키로 키우고 줄일 수 있습니다.")
    if not tr.korean:
        print("  (한글 글꼴을 못 찾아 화면은 영어로 표시합니다)")
    scale, sized, result = 1.25, False, False
    while True:
        ok, frame = cap.read()
        if not ok:
            continue
        dets = detector.detect(frame)
        img = render_preview(frame, dets, tr, H, pick_z, robot, defective, ordered, all_colors)
        if not sized:
            cv2.resizeWindow(win, int(img.shape[1] * scale), int(img.shape[0] * scale))
            sized = True
        cv2.imshow(win, img)
        key = cv2.waitKey(1) & 0xFF
        if key in (13, 10, 32):
            result = True
            break
        if key in (27, ord("q")):
            break
        if key in (ord("+"), ord("=")):
            scale = min(scale * 1.15, 3.0)
            cv2.resizeWindow(win, int(img.shape[1] * scale), int(img.shape[0] * scale))
        elif key in (ord("-"), ord("_")):
            scale = max(scale / 1.15, 0.5)
            cv2.resizeWindow(win, int(img.shape[1] * scale), int(img.shape[0] * scale))
    cv2.destroyWindow(win)
    cv2.waitKey(1)
    return result