"""미션 1: 불량 색 블록들을 골라 '하나의 탑'으로 한 층씩 쌓기 (정상 색 블록은 그대로 둠).

사용법
  python -m scripts.mission.mission1                              실행 후 불량 색을 '쌓을 순서대로' 입력
  python -m scripts.mission.mission1 --reject red blue yellow orange   불량 색 지정 (입력 순서 = 아래층부터)
  python -m scripts.mission.mission1 --normal purple              정상 색 지정 (나머지 전부 불량)
  python -m scripts.mission.mission1 --any-order ...              색 순서 상관없이 집기 쉬운 것부터 쌓기
  python -m scripts.mission.mission1 --check                      탑 자리에 팔이 닿는지만 확인
  python -m scripts.mission.mission1 --reject ... --start-layer 2 탑에 이미 2층이 쌓인 상태에서 이어서 쌓기
  python -m scripts.mission.mission1 --reject ... --per-color 2   색마다 2개씩 쌓기 (기본 1개, 0이면 보이는 만큼 전부)
  (실행하면 확인 창이 먼저 뜹니다. 화면이 맞으면 창에서 Enter → 그때부터 시작·시간 측정.
   창 없이 터미널에서 시작하려면 --no-preview)

필요한 저장 위치(teach.py): look, stack
  stack : 탑을 쌓을 자리의 x, y (카메라 화면 밖에 둘 것). 층 높이는 집기 높이(pick_z) 기준으로 자동 계산.
"""
import argparse
import math
import os
import signal
import time

from core import config
from core.angle import block_yaw_robot
from core.camera import open_camera, load_calib, pixel_to_robot
from core.detector import BlockDetector
from core.preview import preview_and_confirm
from core.robot import Robot


def cfg(name, default):
    return getattr(config, name, default)


def stack_wrist_angle(robot, slot, z_place, r_pick):
    """탑에 놓을 때의 손목 각도.

    집게는 블록을 면으로 쥐고 있으므로, 모든 블록을 '같은 손목 각도'로 놓으면 블록이 전부 같은 방향으로
    쌓인다(지그재그 방지). 집게가 보드 축과 나란한 각도 = 처음 손목 각도 + GRIP_ROT_OFFSET.
    탑 전체를 돌려 보고 싶으면 config.STACK_YAW_ADJ(도)를 조절한다.
    """
    base = robot.r + cfg("GRIP_ROT_OFFSET", 0.0) + cfg("STACK_YAW_ADJ", 0.0)
    ref = robot.r if r_pick is None else r_pick
    # 정사각형은 90° 마다 같은 모양이므로, 지금 각도에서 가장 덜 돌아도 되는 후보부터 본다
    for a in sorted((base + 90.0 * k for k in range(-3, 4)), key=lambda a: abs(a - ref)):
        if robot.reachable(slot["x"], slot["y"], z_place, a)[0]:
            return a
    return None      # 돌 수 있는 각도가 없으면 예전 방식(기본 각도)


stop = False


def on_sigint(sig, frame):
    # 통신 도중에 끊겨 로봇 연결이 꼬이는 것을 막기 위해 깃발만 세움
    global stop
    stop = True
    print("\n[중단 요청] 현재 동작이 끝나면 멈춥니다.")


# ── 색 지정 ───────────────────────────────
def check_colors(colors, names):
    colors = [c.lower() for c in colors]
    bad = [c for c in colors if c not in names]
    if bad:
        raise SystemExit(f"모르는 색: {bad}. 가능한 색: {names}")
    if len(set(colors)) != len(colors):
        raise SystemExit("같은 색을 두 번 입력했습니다.")
    return colors


def ask_defective(names):
    while True:
        print("\n인식 가능한 색:", ", ".join(names))
        s = input("불량 색을 '쌓을 순서대로' 입력하세요 (아래층부터, 공백 구분): ").split()
        try:
            defective = check_colors(s, names) if s else None
        except SystemExit as e:
            print(e)
            continue
        if not defective:
            continue
        normal = [n for n in names if n not in defective]
        print("  정상(그대로 둠):", ", ".join(normal) if normal else "없음")
        print("  불량(탑, 아래→위):", " → ".join(defective))
        if input("이대로 진행할까요? (Enter=예, n=다시 입력): ").strip().lower() != "n":
            return defective


# ── 보조 함수 ─────────────────────────────
def stack_slot(positions, pick_z):
    """탑 자리. x, y 는 저장한 stack 위치, 첫 층 높이(z0)는 '집을 때와 같은 쥐는 높이'(pick_z).

    블록을 pick_z 에서 집으면 블록 바닥이 바닥에 닿아 있다. 그 블록을 같은 쥐는 높이로 들고 있으면
    손목 높이 pick_z 에서 블록 바닥이 바닥에 닿는다. 그래서 층 높이는 pick_z 기준으로 계산한다.
    (stack 에 저장한 z 는 쥔 깊이가 달랐을 수 있어 쓰지 않음. 직접 정하려면 config.TOWER_Z0)
    """
    if "stack" not in positions:
        raise RuntimeError("stack 위치가 없습니다. teach 에서 'save stack' 하세요.")
    x, y, z_saved, _ = positions["stack"]
    z0 = cfg("TOWER_Z0", None)
    if z0 is None:
        z0 = pick_z
    z0 += cfg("TOWER_Z_ADJ", 0.0)
    return {"x": x, "y": y, "z0": z0, "z_saved": z_saved}


def place_height(slot, layer):
    """layer(0부터)층에 블록을 놓을 때의 손목 높이."""
    return slot["z0"] + layer * config.BLOCK_H + cfg("STACK_DROP", 1.5)


def carry_low(pick_z):
    """보드 위에서 블록을 들고 이동할 높이 (보드 위 블록 25mm를 충분히 넘김)."""
    return min(cfg("Z_MAX", 150.0) - 1.0, pick_z + cfg("CARRY_H", 60.0))


def tower_clear(pick_z, z_place):
    """탑 위로 접근할 높이: 들고 있는 블록 바닥이 탑 윗면에서 TOWER_CLEAR 만큼 떠 있게."""
    return min(cfg("Z_MAX", 150.0) - 1.0,
               max(carry_low(pick_z), z_place + cfg("TOWER_CLEAR", 25.0)))


def save_debug(tag, frame, res, mark=None):
    """판단에 쓴 화면을 data/debug/ 에 저장 (박스·색·신뢰도 표시). 잘못된 인식 원인 추적용."""
    if frame is None:
        return
    import cv2
    img = frame.copy()
    for d in res:
        x1, y1, x2, y2 = map(int, d["box"])
        cv2.rectangle(img, (x1, y1), (x2, y2), (0, 255, 0), 2)
        cv2.putText(img, f"{d['color']} {d['conf']:.2f} {d['agree']:.0%}", (x1, y1 - 5),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
    if mark is not None:
        cv2.circle(img, (int(mark[0]), int(mark[1])), 10, (0, 0, 255), 3)
    folder = os.path.join(config.DATA_DIR, "debug")
    os.makedirs(folder, exist_ok=True)
    path = os.path.join(folder, f"{time.strftime('%H%M%S')}_{tag}.jpg")
    cv2.imwrite(path, img)
    print(f"  (화면 저장: {path})")


def isolation(d, res):
    """다른 블록과 얼마나 떨어져 있는지(화면 픽셀). 클수록 집기 안전."""
    others = [o for o in res if o is not d]
    if not others:
        return 1e9
    return min(math.hypot(o["u"] - d["u"], o["v"] - d["v"]) for o in others)


# ── 본 동작 ───────────────────────────────
def run(robot, cap, detector, calib, defective, ordered, t0, start_layer=0, per_color=1):
    H, pick_z = calib["H"], calib["pick_z"]
    slot = stack_slot(config.load_json(config.POSITIONS_FILE, {}), pick_z)
    time_limit = cfg("TIME_LIMIT", 300.0)
    max_retry = cfg("MAX_RETRY", 2)
    low_z = carry_low(pick_z)

    # 탑을 몇 층까지 쌓을 수 있는지: 각 층의 놓는 높이·접근 높이가 한계 안인지 미리 검사
    max_tower = 0
    for layer in range(cfg("MAX_TOWER", 5)):
        zp = place_height(slot, layer)
        ok1, _ = robot.reachable(slot["x"], slot["y"], zp)
        ok2, _ = robot.reachable(slot["x"], slot["y"], tower_clear(pick_z, zp))
        if not (ok1 and ok2):
            break
        max_tower = layer + 1
    if max_tower == 0:
        raise RuntimeError("탑 자리에 닿지 않습니다. stack 위치를 바꾸거나 config 한계값을 확인하세요.")

    tower = ["(이전)"] * start_layer      # 쌓인 색 (아래→위). 이어서 할 때는 이미 쌓인 층을 채워 둠
    fail_count, skip, unreachable = {}, [], []
    total_fail = 0
    cached = None
    empty = unsure = 0
    seq = min(start_layer, len(defective) - 1) if ordered else 0   # 순서 모드에서 지금 쌓을 색의 번호

    # 색마다 몇 개 쌓을지 (per_color=1: 색마다 1개, 0: 보이는 만큼 전부)
    done = {c: 0 for c in defective}
    if ordered and per_color:
        for c in defective[:start_layer]:       # 이어서 할 때 이미 쌓인 색은 완료 처리
            done[c] = per_color

    closed = set()            # 보드에서 더 찾을 수 없어(없거나 닿지 않아) 포기한 색

    def stacked_enough(c):
        return per_color > 0 and done[c] >= per_color

    def finished(c):
        return c in closed or stacked_enough(c)

    def near_skip(d):
        return any(math.hypot(d["u"] - su, d["v"] - sv) <= 25 for su, sv in skip)

    print(f"  탑 자리: x={slot['x']:.0f} y={slot['y']:.0f}  첫 층 손목 z={slot['z0']:.1f} "
          f"(집기 높이 기준, 저장된 stack z={slot['z_saved']:.1f})  최대 {max_tower}층")
    print(f"  쌓는 방식: {'정해진 색 순서 ' + ' → '.join(defective) if ordered else '순서 상관없이'}")
    if start_layer:
        print(f"  이어서 시작: 이미 {start_layer}층이 쌓여 있다고 보고 {start_layer + 1}층부터 쌓습니다.")

    loops = 0
    while not stop:
        loops += 1
        if loops > 300:                      # 만일의 무한 반복 방지
            print("반복 횟수 초과 → 중단")
            break
        if time.time() - t0 > time_limit:
            print("제한 시간 초과 → 중단")
            break

        active = [c for c in defective if not finished(c)]
        if not active:
            print("정한 불량 색을 모두 쌓았습니다 → 완료")
            break
        if len(tower) >= max_tower:
            print(f"탑 최대 높이({max_tower}층) 도달 → 중단")
            break
        if ordered and finished(defective[seq]):     # 이번 색은 다 쌓음 → 바로 다음 색으로
            seq = defective.index(active[0])
            print(f"  다음 색: {defective[seq]}")

        res, frame = cached if cached else detector.detect_stable(cap)
        cached = None

        wanted = {defective[seq]} if ordered else set(active)
        targets = [d for d in res if d["color"] in wanted and not near_skip(d)]

        if not targets:
            empty += 1
            if empty < 2:             # 한 번 못 본 것일 수 있으니 한 번 더 확인
                continue
            empty = 0
            if ordered:
                closed.add(defective[seq])           # 이 색은 더 찾을 수 없음 → 다음 색으로
                rest = [c for c in defective if not finished(c)]
                if rest:
                    print(f"  {defective[seq]} 블록 없음 → 다음 색 {rest[0]}")
                    seq = defective.index(rest[0])
                    continue
                # 모든 색을 처리함. 그래도 못 쌓은 색의 블록이 다시 보이면(숨어 있었거나 떨어진 블록) 다시 시도
                again = [d for d in res if d["color"] in defective
                         and not stacked_enough(d["color"]) and not near_skip(d)]
                if again:
                    closed.clear()
                    seq = defective.index(again[0]["color"])
                    print(f"  남은 {again[0]['color']} 블록이 보여 다시 시도합니다.")
                    continue
            print("남은 불량 블록 없음 → 완료")
            break
        empty = 0

        sure = [d for d in targets if d["agree"] >= 0.8]
        if not sure:
            unsure += 1
            if unsure < 3:
                print("  색 판정이 불안정 → 다시 관찰")
                continue
            sure = targets            # 계속 불안정하면 가장 나은 것으로 진행
        unsure = 0

        target = max(sure, key=lambda d: isolation(d, res))   # 주변과 가장 떨어진 블록부터
        color = target["color"]
        n_before = sum(1 for d in res if d["color"] == color)
        x, y = pixel_to_robot(H, target["u"], target["v"])
        yaw, reliable = block_yaw_robot(frame, target, H)
        r = robot.grip_angle(yaw) if reliable else None

        # 움직이기 전에 이 블록에 팔이 닿는지 검사 (닿지 않으면 시간 낭비 없이 건너뜀)
        ok1, why1 = robot.reachable(x, y, pick_z, r)
        ok2, why2 = robot.reachable(x, y, low_z, r)
        if not (ok1 and ok2):
            print(f"  ⚠ {color} 블록 ({x:.0f},{y:.0f}) 은 팔이 닿지 않아 건너뜁니다: {why1 or why2}")
            skip.append((target["u"], target["v"]))
            unreachable.append((color, x, y, math.hypot(x, y)))
            continue

        z_place = place_height(slot, len(tower))
        print(f"[{time.time() - t0:5.1f}s] {color} 집기 ({x:.0f},{y:.0f}) "
              f"신뢰도 {target['conf']:.2f} 일치율 {target['agree']:.0%} yaw={yaw:+.0f}° "
              f"→ 탑 {len(tower) + 1}층 (손목 z={z_place:.1f})")
        ok, stage = True, "집기"
        try:
            robot.pick(x, y, pick_z, low_z, r=r)
            stage = "탑에 놓기"
            robot.place(slot["x"], slot["y"], z_place, tower_clear(pick_z, z_place),
                        r=stack_wrist_angle(robot, slot, z_place, r))
        except ValueError as e:
            print(f"  이동 실패({stage}):", e)
            ok = False
            try:
                robot.grip_open()
            except Exception:
                pass
        robot.go_named("look")

        if ok:      # 성공 확인: 그 색 블록 수가 줄었는지
            res2, frame2 = detector.detect_stable(cap)
            cached = (res2, frame2)
            if sum(1 for d in res2 if d["color"] == color) < n_before:
                tower.append(color)
                done[color] += 1
                print(f"  성공 → 탑 {len(tower)}층")
            else:
                print("  집기 실패로 판단 (화면의 블록 수가 그대로)")
                save_debug(f"{color}_before", frame, res, (target["u"], target["v"]))
                save_debug(f"{color}_after", frame2, res2, (target["u"], target["v"]))
                ok = False

        if not ok:
            total_fail += 1
            key = (color, round(target["u"] / 20), round(target["v"] / 20))
            fail_count[key] = fail_count.get(key, 0) + 1
            if fail_count[key] >= max_retry:
                print("  이 블록은 포기합니다.")
                skip.append((target["u"], target["v"]))

    elapsed = time.time() - t0
    print("\n══════ 결과 ══════")
    print(f"  탑 (아래→위): {' → '.join(tower) if tower else '없음'}  ({len(tower)}층)")
    for color, ux, uy, rad in unreachable:
        print(f"  ⚠ 닿지 않아 못 쌓은 블록: {color} ({ux:.0f},{uy:.0f}) 반경 {rad:.0f}mm")
    print(f"  실패 횟수: {total_fail}   소요 시간: {elapsed:.1f}초 ({elapsed / 60:.1f}분)")
    return tower


def check_slot(robot, calib):
    """탑 자리에 팔이 닿는지 확인 (블록 집지 않음). 자리를 비워 두세요."""
    pick_z = calib["pick_z"]
    slot = stack_slot(config.load_json(config.POSITIONS_FILE, {}), pick_z)
    print(f"탑 자리 x={slot['x']:.0f} y={slot['y']:.0f}  첫 층 손목 z={slot['z0']:.1f} "
          f"(저장된 stack z={slot['z_saved']:.1f})")
    robot.grip_open()
    for layer in range(cfg("MAX_TOWER", 5)):
        zp = place_height(slot, layer)
        ok, why = robot.reachable(slot["x"], slot["y"], tower_clear(pick_z, zp))
        if not ok:
            print(f"{layer + 1}층: 접근 높이가 한계 밖 → {why}")
            break
        print(f"{layer + 1}층 (놓는 높이 z={zp:.1f}, 접근 z={tower_clear(pick_z, zp):.1f}) 로 이동...")
        try:
            robot.travel(slot["x"], slot["y"], zp + 10, tower_clear(pick_z, zp), lift_first=False)
            print("  OK")
        except ValueError as e:
            print("  닿지 않음:", e)
            robot.go_named("look")
            break
    robot.go_named("look")


def main():
    ap = argparse.ArgumentParser()
    g = ap.add_mutually_exclusive_group()
    g.add_argument("--reject", nargs="+", help="불량 색, 쌓을 순서대로 (예: red blue yellow orange)")
    g.add_argument("--normal", nargs="+", help="정상 색 (나머지는 전부 불량)")
    ap.add_argument("--any-order", action="store_true", help="색 순서 상관없이 쌓기")
    ap.add_argument("--check", action="store_true", help="탑 자리 도달 확인만")
    ap.add_argument("--no-preview", action="store_true", help="확인 창 없이 터미널에서 Enter 로 시작")
    ap.add_argument("--per-color", type=int, default=1,
                    help="색마다 쌓을 개수 (기본 1, 0이면 보이는 만큼 전부)")
    ap.add_argument("--start-layer", type=int, default=0,
                    help="탑에 이미 쌓인 층 수 (중간에 멈췄다가 이어서 할 때)")
    args = ap.parse_args()

    calib = load_calib()
    detector = BlockDetector()
    names = list(detector.names.values())

    if not args.check:
        if args.reject:
            defective = check_colors(args.reject, names)
        elif args.normal:
            normal = check_colors(args.normal, names)
            defective = [n for n in names if n not in normal]
        else:
            defective = ask_defective(names)
        normal = [n for n in names if n not in defective]
        print("\n정상(그대로 둠):", ", ".join(normal) if normal else "없음")
        print("불량(탑, 아래→위):", " → ".join(defective))

    try:
        robot = Robot()
    except RuntimeError as e:
        raise SystemExit(f"[오류] {e}")
    cap = open_camera()
    try:
        robot.go_named("look")
        if args.check:
            check_slot(robot, calib)
            return
        if args.no_preview:
            input("\n준비되면 Enter (누르는 순간부터 시간을 측정합니다)")
        else:
            # 로봇이 보는 화면에 색·불량/정상을 표시 → 맞으면 창에서 Enter 로 시작
            if not preview_and_confirm(cap, detector, calib["H"], calib["pick_z"], robot,
                                       defective, not args.any_order):
                print("취소했습니다.")
                return
        print("\n시작! (지금부터 시간을 측정합니다)")
        signal.signal(signal.SIGINT, on_sigint)
        run(robot, cap, detector, calib, defective, not args.any_order, time.time(),
            args.start_layer, args.per_color)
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


if __name__ == "__main__":
    main()