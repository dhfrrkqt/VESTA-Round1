"""로봇 통신 진단 도구. (다른 파일은 건드리지 않고, 이 파일만 단독으로 실행)

  python -m scripts.diagnostics.diag_comm src                   pydobot 이 로봇 응답을 읽는 방식(소스) 출력
  python -m scripts.diagnostics.diag_comm latency               로봇 응답이 얼마나 늦게 오는지 측정 (팔은 안 움직임)
  python -m scripts.diagnostics.diag_comm latency --load        같은 측정을 CPU를 바쁘게 만든 상태에서 (YOLO 돌릴 때와 비교용)
  python -m scripts.diagnostics.diag_comm motion                짧은 왕복 이동을 반복해 응답 실패 횟수/시점 측정 (팔이 움직임!)

결과는 화면과 data/logs/diag_comm.log 에 남는다.
"""
import argparse
import glob
import inspect
import math
import multiprocessing as mp
import os
import signal
import time

from core import config
from pydobot import Dobot
from pydobot.message import Message

LOG_DIR = os.path.join(config.DATA_DIR, "logs")
os.makedirs(LOG_DIR, exist_ok=True)
LOG = os.path.join(LOG_DIR, "diag_comm.log")
stop = False


def on_sigint(sig, frm):
    global stop
    stop = True
    print("\n[중단 요청] 현재 측정이 끝나면 요약을 출력합니다.")


def out(*a):
    s = " ".join(str(x) for x in a)
    print(s)
    with open(LOG, "a", encoding="utf-8") as f:
        f.write(s + "\n")


def find_port():
    p = config.ROBOT_PORT
    if os.path.exists(p):
        return p
    ports = sorted(glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*"))
    if len(ports) == 1:
        return ports[0]
    raise SystemExit(f"로봇 포트를 찾을 수 없습니다 ({p}, 후보 {ports})")


def raw_pose_latency(dev, timeout=1.0):
    """GetPose 를 직접 보내고 '첫 바이트가 올 때까지' 걸린 시간을 잰다.
    반환: (첫 응답까지 초 또는 None, 받은 바이트 수, 보내기 전에 이미 버퍼에 남아 있던 바이트 수)"""
    msg = Message()
    msg.id = 10          # GetPose
    msg.ctrl = 0
    dev.lock.acquire()
    try:
        stale = dev.ser.in_waiting
        if stale:
            dev.ser.read_all()
        dev.ser.write(msg.bytes())
        t0 = time.perf_counter()
        first = None
        while time.perf_counter() - t0 < timeout:
            if dev.ser.in_waiting:
                first = time.perf_counter() - t0
                break
            time.sleep(0.0005)
        time.sleep(0.03)                       # 나머지 바이트가 도착할 시간
        data = dev.ser.read_all()
    finally:
        dev.lock.release()
    return first, len(data), stale


def _burn():
    while True:
        sum(i * i for i in range(10000))


# ── 1) 소스 확인 ──────────────────────────
def cmd_src(args):
    import pydobot.dobot as d
    for name in ("_send_command", "_send_message", "_read_message"):
        try:
            print(inspect.getsource(getattr(d.Dobot, name)))
        except Exception as e:
            print(f"{name}: 소스를 읽지 못함 ({e})")
    print("→ _read_message 에서 time.sleep(…) 뒤에 read_all() 로 '그 순간 도착한 것만' 읽고,"
          "\n  비어 있으면 None 을 돌려주는지 확인하세요. (None → 'NoneType' 에러의 직접 원인)")


# ── 2) 응답 지연 측정 ─────────────────────
def cmd_latency(args):
    dev = Dobot(port=find_port(), verbose=False)
    burners = []
    if args.load:
        n = max(1, (os.cpu_count() or 2) - 1)
        burners = [mp.Process(target=_burn, daemon=True) for _ in range(n)]
        for b in burners:
            b.start()
        out(f"[부하] CPU 프로세스 {n}개로 바쁘게 만든 상태에서 측정")
    signal.signal(signal.SIGINT, on_sigint)
    out(f"\n===== latency {time.strftime('%Y-%m-%d %H:%M:%S')}  samples={args.samples}  load={args.load} =====")

    lat, nores, stale_cnt, short = [], 0, 0, 0
    t_start = time.time()
    for i in range(args.samples):
        if stop:
            break
        first, nbytes, stale = raw_pose_latency(dev)
        if stale:
            stale_cnt += 1
        if first is None:
            nores += 1
            out(f"  #{i} 응답 없음 (1초 안에 못 받음)  t={time.time() - t_start:.0f}s")
        else:
            lat.append(first * 1000)
            if first > 0.1:
                out(f"  #{i} 늦은 응답 {first * 1000:.0f} ms  t={time.time() - t_start:.0f}s")
        if nbytes and nbytes < 30:
            short += 1
        time.sleep(args.gap)

    for b in burners:
        b.terminate()
    if lat:
        s = sorted(lat)
        pct = lambda p: s[min(len(s) - 1, int(len(s) * p))]
        out(f"\n측정 {len(lat) + nores}회 / 응답 없음 {nores}회 / 보내기 전 남은 데이터 있던 횟수 {stale_cnt}회")
        out(f"지연(ms): 평균 {sum(s) / len(s):.1f}  중앙 {pct(.5):.1f}  95% {pct(.95):.1f}  최대 {s[-1]:.1f}")
        bins = [(0, 20), (20, 50), (50, 100), (100, 200), (200, 1000)]
        for lo, hi in bins:
            c = sum(1 for v in s if lo <= v < hi)
            out(f"  {lo:3d}~{hi:<4d}ms : {c:4d}회 {'#' * min(60, c * 60 // max(1, len(s)))}")
        late = sum(1 for v in s if v >= 100)
        out(f"\n▶ 100ms 이상 늦은 응답: {late}회 ({late * 100 / len(s):.2f}%)  ← pydobot 은 약 0.1초만 기다림")
    try:
        dev.close()
    except Exception:
        pass


# ── 3) 이동 반복 ──────────────────────────
def cmd_motion(args):
    dev = Dobot(port=find_port(), verbose=False)
    x, y, z, r, *_ = dev.pose()
    if not (100 <= math.hypot(x, y + args.step) <= 330 and 100 <= math.hypot(x, y) <= 330):
        raise SystemExit("현재 위치에서 y 방향 왕복이 작업 반경을 벗어납니다. 팔을 보드 위쪽 중간으로 옮긴 뒤 다시 하세요.")
    signal.signal(signal.SIGINT, on_sigint)
    out(f"\n===== motion {time.strftime('%Y-%m-%d %H:%M:%S')}  cycles={args.cycles} step={args.step}mm "
        f"시작=({x:.0f},{y:.0f},{z:.0f}) =====")
    fails, durations = [], []
    total_moves = 0
    t_start = time.time()
    consecutive = 0
    for i in range(args.cycles):
        if stop:
            break
        for label, ty in (("+", y + args.step), ("원위치", y)):
            t0 = time.time()
            total_moves += 1
            try:
                dev.move_to(x, ty, z, r, wait=True)
                durations.append(time.time() - t0)
                consecutive = 0
            except Exception as e:
                consecutive += 1
                time.sleep(1.0)
                first, nbytes, stale = raw_pose_latency(dev)
                alive = first is not None
                fails.append((i + 1, label, time.time() - t_start, type(e).__name__, alive, stale))
                out(f"  ✗ 사이클 {i + 1} {label}: {type(e).__name__}  경과 {time.time() - t_start:.0f}s  "
                    f"(실패 직후 로봇 응답: {'있음' if alive else '없음'}, 버퍼에 남은 데이터 {stale}바이트)")
                if consecutive >= 3:
                    out("  연속 3회 실패 → 중단 (알람이거나 통신 끊김)")
                    break
        else:
            continue
        break

    dur = sum(durations) / len(durations) if durations else 0
    out(f"\n이동 {total_moves}회 중 실패 {len(fails)}회 ({len(fails) * 100 / max(1, total_moves):.1f}%)  "
        f"평균 이동 시간 {dur:.2f}s  총 {time.time() - t_start:.0f}s")
    if fails:
        out("실패한 사이클 번호:", [f[0] for f in fails])
        recovered = sum(1 for f in fails if f[4])
        out(f"실패 직후에도 로봇이 응답한 경우: {recovered}/{len(fails)}  (→ 응답만 놓친 일시적 통신 문제 가능성)")
    try:
        dev.move_to(x, y, z, r, wait=True)
        dev.close()
    except Exception:
        pass


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("src")
    p = sub.add_parser("latency")
    p.add_argument("--samples", type=int, default=600)
    p.add_argument("--gap", type=float, default=0.05, help="측정 사이 대기(초)")
    p.add_argument("--load", action="store_true")
    p = sub.add_parser("motion")
    p.add_argument("--cycles", type=int, default=40)
    p.add_argument("--step", type=float, default=30.0, help="왕복 거리(mm)")
    args = ap.parse_args()
    {"src": cmd_src, "latency": cmd_latency, "motion": cmd_motion}[args.cmd](args)


if __name__ == "__main__":
    main()
