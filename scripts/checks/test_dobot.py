from pydobot import Dobot

device = Dobot(port='/dev/ttyACM0', verbose=True)

x, y, z, r, *_ = device.pose()
print(f"현재 위치: x={x:.1f}, y={y:.1f}, z={z:.1f}, r={r:.1f}")

# 위로 20mm 이동 후 원위치
device.move_to(x, y, z + 20, r, wait=True)
device.move_to(x, y, z, r, wait=True)

device.close()