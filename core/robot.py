"""DOBOT Magician Lite 제어 래퍼 (pydobot 기반)."""
import glob
import math
import os
import time

from pydobot import Dobot
from pydobot.message import Message

from core import config


def find_robot_port(preferred):
    """설정한 포트가 없으면 현재 보이는 시리얼 포트를 찾아봄 (번호가 바뀌는 경우 대비)."""
    if os.path.exists(preferred):
        return preferred
    ports = sorted(glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*"))
    if len(ports) == 1:
        print(f"[알림] {preferred} 가 없어 {ports[0]} 를 대신 사용합니다.")
        return ports[0]
    if not ports:
        raise RuntimeError(
            f"로봇 포트 {preferred} 가 없고 시리얼 장치도 하나도 보이지 않습니다. "
            "로봇 전원이 켜져 있는지, USB 케이블이 PC에 꽂혀 있는지 확인하세요.")
    raise RuntimeError(
        f"로봇 포트 {preferred} 가 없습니다. 보이는 시리얼 포트가 여러 개입니다: {ports}. "
        "어느 것이 로봇인지 확인해 config.ROBOT_PORT 를 수정하세요 "
        "(ls -l /dev/serial/by-id/ 로 장치 이름을 볼 수 있습니다).")


class Robot:
    def __init__(self, port=None):
        port = find_robot_port(port or config.ROBOT_PORT)
        try:
            self.dev = Dobot(port=port, verbose=False)
        except Exception as e:
            raise RuntimeError(
                f"로봇 포트 {port} 를 열 수 없습니다 ({e}). "
                "권한 문제(dialout 그룹)이거나 다른 프로그램이 로봇을 쓰고 있을 수 있습니다.")
        self.set_speed(config.MOVE_SPEED, config.MOVE_ACCEL)
        self.r = self.pose()[3]  # 손목 회전값은 시작 값으로 고정

    # ── 기본 동작 ─────────────────────────
    def pose(self):
        x, y, z, r, *_ = self.dev.pose()
        return x, y, z, r

    def set_speed(self, v, a=None):
        self.dev.speed(v, a if a is not None else v)

    def check_target(self, x, y, z, r=None):
        """로봇에 보내기 전에 도달 가능 여부를 검사. 안 되면 ValueError, 되면 쓸 손목 각도 반환."""
        dist = math.hypot(x, y)
        if not (config.WORK_R_MIN <= dist <= config.WORK_R_MAX):
            raise ValueError(f"작업 반경 밖 좌표: ({x:.1f}, {y:.1f}) 반경 {dist:.1f}mm")
        z_max = getattr(config, "Z_MAX", 150.0)
        if z > z_max:
            raise ValueError(f"높이 한계 초과: z={z:.1f} (최대 {z_max:.1f})")

        # J1(베이스 회전) 한계: 스펙 ±90° → 여유를 두고 제한
        j1 = math.degrees(math.atan2(y, x))
        j1_lim = getattr(config, "J1_LIMIT", 85.0)
        if abs(j1) > j1_lim:
            raise ValueError(f"베이스 회전 한계 초과: J1={j1:.0f}° (최대 ±{j1_lim:.0f}°)")

        # J4(손목 회전) 한계: 스펙 ±135°. 도봇의 R은 J1 + J4 이므로 J4 = R - J1
        rr = self.r if r is None else r
        j4 = (rr - j1 + 180.0) % 360.0 - 180.0
        j4_lim = getattr(config, "J4_LIMIT", 130.0)
        if abs(j4) > j4_lim:
            raise ValueError(f"손목 회전 한계 초과: J4={j4:.0f}° (최대 ±{j4_lim:.0f}°)")
        return rr

    def reachable(self, x, y, z, r=None):
        """(가능 여부, 사유) — 움직이지 않고 좌표만 검사."""
        try:
            self.check_target(x, y, z, r)
            return True, ""
        except ValueError as e:
            return False, str(e)

    def move(self, x, y, z, r=None):
        rr = self.check_target(x, y, z, r)
        try:
            self.dev.move_to(x, y, z, rr, wait=True)
        except AttributeError:
            # 로봇이 응답하지 않음 (알람 / 도달 불가 / 통신 끊김)
            raise RuntimeError(
                "로봇이 응답하지 않습니다. LED가 빨간색이면 알람 상태입니다. "
                "전원을 껐다 켠 뒤 다시 실행하세요.")

        # 명령은 받았지만 실제로는 안 움직인 경우 감지 (도달 불가 위치 등)
        ax, ay, az, _ = self.pose()
        err = math.sqrt((ax - x) ** 2 + (ay - y) ** 2 + (az - z) ** 2)
        if err > 5.0:
            raise ValueError(
                f"목표에 도달하지 못했습니다 (오차 {err:.0f}mm). 팔이 닿지 않는 위치이거나 "
                f"알람 상태입니다. 현재 위치: ({ax:.1f}, {ay:.1f}, {az:.1f})")

    def travel(self, x, y, z, safe_z, slow_down=True, r=None, lift_first=True):
        """안전 이동: 위로 올라가기 → 수평 이동(+손목 회전) → (천천히) 내려가기.
        r: 목표 손목 각도(도). None이면 시작 시 각도 유지.
        lift_first=False: 지금보다 높은 이동 높이가 필요할 때 제자리에서 올리지 않고
                          대각선으로 올라가며 이동 (멀리 뻗은 자세에서 높이 못 올라가는 문제 회피)."""
        cx, cy, cz, _ = self.pose()
        # 이동 높이: 현재 높이가 더 높아도 그 높이로 옆 이동하지 않는다.
        # (촬영 자세처럼 높은 곳은 옆으로 갈수록 팔이 닿는 높이가 낮아져서 막힘)
        top = min(max(safe_z, z), getattr(config, "Z_MAX", 150.0))
        if abs(cz - top) > 1 and (cz > top or lift_first):
            self.move(cx, cy, top)      # 현재 위치에서 이동 높이로 (높으면 내려가고, 낮으면 올라감)
        self.move(x, y, top, r)
        zone = getattr(config, "SLOW_ZONE", 25.0)
        if slow_down and top - z > zone:
            self.move(x, y, z + zone, r)          # 위쪽 구간은 빠르게
        if slow_down:
            self.set_speed(config.SLOW_SPEED)
        try:
            self.move(x, y, z, r)                  # 마지막 구간만 천천히
        finally:
            self.set_speed(config.MOVE_SPEED, config.MOVE_ACCEL)

    # ── 그리퍼 ────────────────────────────
    def grip_open(self):
        self.dev.grip(False)
        time.sleep(config.GRIP_DELAY)

    def grip_close(self):
        self.dev.grip(True)
        time.sleep(config.GRIP_DELAY)

    def pump_off(self):
        self.dev.suck(False)

    # ── 집기 / 놓기 ───────────────────────
    def pick(self, x, y, z, safe_z, r=None):
        self.grip_open()
        self.travel(x, y, z, safe_z, r=r)
        self.grip_close()
        self.move(x, y, safe_z, r)

    def place(self, x, y, z, safe_z, r=None):
        self.travel(x, y, z, safe_z, r=r, lift_first=False)
        self.grip_open()
        self.move(x, y, safe_z, r)

    def grip_angle(self, yaw_deg):
        """블록 방향(yaw, 도)에 맞춘 손목 각도. 방향이 반대로 돌면 config.GRIP_ROT_SIGN = -1."""
        sign = getattr(config, "GRIP_ROT_SIGN", 1.0)
        off = getattr(config, "GRIP_ROT_OFFSET", 0.0)
        return self.r + sign * yaw_deg + off

    def go_home(self, positions):
        if "home" in positions:
            hx, hy, hz, _ = positions["home"]
            self.travel(hx, hy, hz, hz, slow_down=False)

    def go_named(self, name):
        """teach.py로 저장한 위치(예: look, home)로 이동.

        가까운 위치에서 곧바로 높이 올라가면 팔이 닿지 않는 경우가 있어서,
        '낮은 높이로 옆으로 이동 → 목표 지점에서 올라가기/내려가기' 순서로 움직인다.
        """
        positions = config.load_json(config.POSITIONS_FILE, {})
        if name not in positions:
            raise KeyError(f"'{name}' 위치가 없습니다. teach.py에서 'save {name}' 하세요.")
        x, y, z, _ = positions[name]
        cx, cy, cz, _ = self.pose()
        clear = min(z, getattr(config, "CLEAR_Z", 60.0))   # 보드 위 블록을 넘는 최소 높이
        if cz < clear - 1:
            self.move(cx, cy, clear)                        # 제자리에서 최소 높이까지만 올림
        h = max(clear, min(cz, z))                          # 옆으로 이동할 높이
        self.move(x, y, h)
        if abs(h - z) > 1:
            self.move(x, y, z)                              # 목표 지점에서 최종 높이로

    # ── 오류 처리 ─────────────────────────
    def clear_alarm(self):
        """알람(빨간 LED) 해제 시도. 안 되면 전원을 껐다 켜세요."""
        try:
            msg = Message()
            msg.id = 20      # ClearAllAlarmsState
            msg.ctrl = 0x01
            self.dev._send_command(msg)
            self.dev._set_queued_cmd_clear()
            self.dev._set_queued_cmd_start_exec()
            return True
        except Exception as e:
            print("알람 해제 실패:", e)
            return False

    def close(self):
        try:
            self.pump_off()
        finally:
            self.dev.close()