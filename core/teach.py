"""키보드로 로봇을 조금씩 움직여 위치를 저장하는 티칭 도구."""
import math

from core import config
from core.robot import Robot

HELP = """
───────────── 명령어 ─────────────
 w / s : x 앞 / 뒤      a / d : y 왼 / 오
 q / e : z 위 / 아래
 j / l : 베이스를 중심으로 왼쪽 / 오른쪽 회전 (반경 유지, 간격=호 길이 mm)
 숫자   : 이동 간격(mm) 변경  예) 2
 o / c : 그리퍼 열기 / 닫기
 p     : 현재 위치 출력
 save 이름 : 현재 위치 저장  예) save home
 go 이름   : 저장된 위치로 이동
 del 이름  : 저장된 위치 삭제
 list  : 저장된 위치 목록
 h     : 도움말    x : 종료
──────────────────────────────────
"""

MOVES = {
    "w": (1, 0, 0), "s": (-1, 0, 0),
    "a": (0, 1, 0), "d": (0, -1, 0),
    "q": (0, 0, 1), "e": (0, 0, -1),
}


def jog_loop(robot, finish_word=None):
    """finish_word 입력 시 현재 위치를 반환, x 입력 시 None 반환."""
    step = 10.0
    positions = config.load_json(config.POSITIONS_FILE, {})
    print(HELP)
    if finish_word:
        print(f"위치를 맞춘 뒤 '{finish_word}' 를 입력하세요.")

    while True:
        cmd = input(f"[간격 {step:g}mm] > ").strip()
        if not cmd:
            continue
        x, y, z, r = robot.pose()
        try:
            if cmd in MOVES:
                dx, dy, dz = MOVES[cmd]
                robot.move(x + dx * step, y + dy * step, z + dz * step)
            elif cmd in ("j", "l"):
                r_xy = math.hypot(x, y)
                dth = (step / r_xy) * (1 if cmd == "j" else -1)
                c, s = math.cos(dth), math.sin(dth)
                robot.move(x * c - y * s, x * s + y * c, z)
            elif cmd.replace(".", "", 1).isdigit():
                step = float(cmd)
            elif cmd == "o":
                robot.grip_open()
            elif cmd == "c":
                robot.grip_close()
            elif cmd == "p":
                print(f"x={x:.1f}  y={y:.1f}  z={z:.1f}  r={r:.1f}")
            elif cmd.startswith("save "):
                name = cmd[5:].strip()
                positions[name] = [x, y, z, r]
                config.save_json(config.POSITIONS_FILE, positions)
                print(f"'{name}' 저장: x={x:.1f} y={y:.1f} z={z:.1f}")
            elif cmd.startswith("go "):
                name = cmd[3:].strip()
                if name not in positions:
                    print("없는 이름입니다.")
                    continue
                px, py, pz, _ = positions[name]
                robot.travel(px, py, pz, max(pz, z) + 30)
            elif cmd.startswith("del "):
                name = cmd[4:].strip()
                if positions.pop(name, None) is None:
                    print("없는 이름입니다.")
                else:
                    config.save_json(config.POSITIONS_FILE, positions)
                    print(f"'{name}' 삭제")
            elif cmd == "list":
                for k, v in positions.items():
                    print(f"  {k:12s} x={v[0]:.1f} y={v[1]:.1f} z={v[2]:.1f}")
            elif cmd == "h":
                print(HELP)
            elif finish_word and cmd == finish_word:
                return robot.pose()
            elif cmd == "x":
                return None
            else:
                print("알 수 없는 명령 (h: 도움말)")
        except ValueError as e:
            print("이동 거부:", e)
        except RuntimeError as e:
            print(e)
            return None


if __name__ == "__main__":
    robot = Robot()
    try:
        jog_loop(robot)
    finally:
        robot.close()
