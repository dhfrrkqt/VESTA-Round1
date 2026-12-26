"""기존 프로그램을 '수정 없이' 통신 기록과 함께 실행하는 도구.

  python -m scripts.diagnostics.run_logged scripts/mission/mission1.py --reject yellow red blue purple orange
  python -m scripts.diagnostics.run_logged scripts/mission/mission1.py --reject ... --no-rescue     (늦은 응답을 구제하지 않고 기록만)

pydobot 이 로봇 응답을 못 받았을 때(= 'NoneType' 에러의 직접 원인)
  · 어떤 명령이었는지, 실행 시작 후 몇 초, 몇 번째 명령이었는지
  · 응답이 '늦게라도 오는지'(몇 ms 뒤) 아니면 '끝내 안 오는지'
를 data/logs/comm_events.log 에 남긴다. 기본은 늦게 온 응답을 정상 처리해서 미션이 계속되게 한다.
"""
import atexit
import os
import runpy
import sys
import time

from core import config
from pydobot import dobot as _d
from pydobot.message import Message

NO_RESCUE = "--no-rescue" in sys.argv
if NO_RESCUE:
    sys.argv.remove("--no-rescue")
EXTRA_WAIT = 1.5          # 응답이 안 오면 이만큼(초) 더 기다려 본다
LOG_DIR = os.path.join(config.DATA_DIR, "logs")
os.makedirs(LOG_DIR, exist_ok=True)
LOG = os.path.join(LOG_DIR, "comm_events.log")
NAMES = {10: "GetPose", 20: "GetAlarmsState", 21: "ClearAlarms", 62: "흡착(펌프)", 63: "그리퍼",
         80: "관절 파라미터", 81: "좌표 파라미터", 83: "속도 설정", 84: "이동(PTP)",
         240: "큐 실행 시작", 245: "큐 비우기", 246: "큐 진행 확인"}

state = {"cmds": 0, "last_id": None, "last_t": 0.0, "none": 0, "rescued": 0, "lost": 0,
         "t0": time.time(), "by_id": {}}


def log(s):
    line = f"[{time.strftime('%H:%M:%S')}] {s}"
    print(line, file=sys.stderr)
    with open(LOG, "a", encoding="utf-8") as f:
        f.write(line + "\n")


_orig_send = _d.Dobot._send_message
_orig_read = _d.Dobot._read_message


def _send(self, msg):
    state["cmds"] += 1
    state["last_id"] = getattr(msg, "id", None)
    state["last_t"] = time.time()
    return _orig_send(self, msg)


def _read(self):
    msg = _orig_read(self)
    if msg is not None:
        return msg
    cid = state["last_id"]
    name = NAMES.get(cid, f"id {cid}")
    state["none"] += 1
    state["by_id"][name] = state["by_id"].get(name, 0) + 1
    t0 = time.perf_counter()
    late = None
    while time.perf_counter() - t0 < EXTRA_WAIT:
        if self.ser.in_waiting:
            late = 100 + (time.perf_counter() - t0) * 1000      # 명령 후 대략 몇 ms 만에 왔는지
            break
        time.sleep(0.002)
    where = f"실행 {time.time() - state['t0']:.0f}초, {state['cmds']}번째 명령, 명령={name}"
    if late is None:
        state["lost"] += 1
        log(f"✗ 응답 끝내 안 옴 (+{EXTRA_WAIT:.1f}초 대기해도)  {where}")
        return None
    time.sleep(0.03)
    b = self.ser.read_all()
    if NO_RESCUE or not b:
        log(f"△ 늦은 응답 약 {late:.0f}ms (구제 안 함)  {where}")
        return None
    state["rescued"] += 1
    log(f"△ 늦은 응답 약 {late:.0f}ms → 정상 처리로 구제  {where}")
    return Message(b)


_d.Dobot._send_message = _send
_d.Dobot._read_message = _read


def summary():
    el = time.time() - state["t0"]
    log(f"요약: {el:.0f}초 동안 명령 {state['cmds']}회, 응답 놓침 {state['none']}회 "
        f"(구제 {state['rescued']} / 끝내 안 옴 {state['lost']})  명령별: {state['by_id'] or '없음'}")


atexit.register(summary)

if len(sys.argv) < 2:
    raise SystemExit("사용법: python -m scripts.diagnostics.run_logged scripts/mission/mission1.py [원래 옵션들]")
sys.argv = sys.argv[1:]
log(f"시작: {' '.join(sys.argv)}  (구제 {'끔' if NO_RESCUE else '켬'})")
sys.path.insert(0, config.BASE_DIR)
runpy.run_path(sys.argv[0], run_name="__main__")
