from pydobot import Dobot
import time

device = Dobot(port='/dev/ttyACM0', verbose=False)

print("그리퍼 닫기")
device.grip(True)
time.sleep(1.5)

print("그리퍼 열기")
device.grip(False)
time.sleep(1.5)

# 펌프 끄기 (공압 유지 방지)
device.suck(False)

device.close()