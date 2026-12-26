"""도봇 경보(알람) 확인/해제 도구. 다른 프로그램은 모두 끄고 단독으로 실행하세요.

  python -m scripts.diagnostics.alarm_tool            현재 걸린 경보를 읽어서 보여줌 (팔은 안 움직임)
  python -m scripts.diagnostics.alarm_tool --clear    경보를 해제하고 명령 대기열을 비운 뒤 다시 읽어서 확인

경보가 걸리면 로봇은 이동 명령(SET_PTP_CMD)에 답하지 않는다. 경보는 해제 명령을 보내거나
전원을 껐다 켜기 전까지 남아 있다. (pydobot 은 경보를 읽거나 해제하는 기능이 없다)
오류가 난 직후, 전원을 끄기 전에 실행해야 원인을 볼 수 있다.
"""
import argparse
import glob
import importlib
import os
import time

import pydobot.dobot as d
from pydobot import Dobot
from pydobot.message import Message


def _imp(name):
    """core 패키지(정리된 구조)를 먼저 찾고, 없으면 같은 폴더의 모듈(예전 구조)을 쓴다."""
    try:
        return importlib.import_module(f"core.{name}")
    except ModuleNotFoundError as e:
        if e.name not in ("core", f"core.{name}"):
            raise
        return importlib.import_module(name)


config = _imp("config")

# 경보 번호 설명 (Dobot Magician ALARM 문서 기준. ? 표시는 순서로 추정한 것)
KNOWN = {
    0x11: "계획 단계: 목표 지점이 작업 영역 밖 (역운동학 해 없음)",
    0x12: "계획 단계: 목표 지점이 관절 한계를 넘음",
    0x21: "이동 중: 경로가 작업 영역을 벗어남 (역운동학 오류)",
    0x22: "이동 중: 관절 한계를 넘음",
    0x40: "관절1 + 방향 한계", 0x41: "관절1 - 방향 한계",
    0x42: "관절2 + 방향 한계 (?)", 0x43: "관절2 - 방향 한계 (?)",
    0x44: "관절3 + 방향 한계 (?)", 0x45: "관절3 - 방향 한계 (?)",
    0x46: "관절4 + 방향 한계 (?)", 0x47: "관절4 - 방향 한계 (?)",
    0x48: "평행사변형 + 한계", 0x49: "평행사변형 - 한계",
}


def find_port():
    p = config.ROBOT_PORT
    if os.path.exists(p):
        return p
    ports = sorted(glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*"))
    if len(ports) == 1:
        print(f"[알림] {p} 가 없어 {ports[0]} 를 대신 사용합니다.")
        return ports[0]
    raise SystemExit(f"로봇 포트를 찾을 수 없습니다 ({p}, 후보 {ports}). ls -l /dev/ttyACM* 로 확인하세요.")


def _member(*words):
    """pydobot 의 명령 ID 목록에서 이름에 words 가 모두 들어간 것을 찾는다."""
    for m in d.CommunicationProtocolIDs:
        if all(w in m.name for w in words):
            return m
    raise SystemExit(f"pydobot 에서 {words} 명령을 찾지 못했습니다. (pydobot 버전이 다름)")


def _ctrl(name, fallback):
    cv = getattr(d, "ControlValues", None)
    return getattr(cv, name) if cv is not None and hasattr(cv, name) else fallback


def read_alarms(dev):
    msg = Message()
    msg.id = _member("GET", "ALARM")
    msg.ctrl = _ctrl("ZERO", 0)
    resp = dev._send_command(msg)
    if resp is None:
        raise SystemExit("로봇이 경보 조회에도 답하지 않습니다. 전원/USB 연결을 확인하세요.")
    params = bytes(resp.params)
    codes = []
    for i, b in enumerate(params[:16]):
        for bit in range(8):
            if b & (1 << bit):
                codes.append(i * 8 + bit)      # 바이트 i 의 bit → 경보 번호 (낮은 번호가 낮은 비트)
    return params[:16], codes


def clear_alarms(dev):
    msg = Message()
    msg.id = _member("CLEAR", "ALARM")
    msg.ctrl = _ctrl("ONE", 1)                  # rw=1, 대기열 아님
    dev._send_command(msg)
    for fn in ("_set_queued_cmd_clear", "_set_queued_cmd_start_exec"):
        try:
            getattr(dev, fn)()
        except Exception as e:
            print(f"  ({fn} 실패: {e})")


def show(raw, codes):
    print(f"  원본 16바이트: {raw.hex(' ')}")
    if not codes:
        print("  ✔ 활성 경보 없음")
        return
    print(f"  ⚠ 활성 경보 {len(codes)}개")
    for c in codes:
        print(f"    0x{c:02X} : {KNOWN.get(c, '(설명 목록에 없음 — 번호로 Dobot 경보 문서 확인)')}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--clear", action="store_true", help="경보 해제")
    args = ap.parse_args()

    dev = Dobot(port=find_port(), verbose=False)
    try:
        print("현재 경보 상태:")
        raw, codes = read_alarms(dev)
        show(raw, codes)
        if args.clear:
            print("\n경보를 해제합니다...")
            clear_alarms(dev)
            time.sleep(0.5)
            print("해제 후 상태:")
            raw, codes = read_alarms(dev)
            show(raw, codes)
            if codes:
                print("\n해제되지 않았습니다. 로봇 전원을 껐다 켜세요.")
            else:
                print("\n이제 `python -m core.teach` 에서 `go look` 등 작은 이동으로 로봇이 움직이는지 확인하세요.")
        elif codes:
            print("\n→ 경보를 지우려면: python -m scripts.diagnostics.alarm_tool --clear   (안 되면 전원을 껐다 켜기)")
    finally:
        try:
            dev.close()
        except Exception:
            pass


if __name__ == "__main__":
    main()
