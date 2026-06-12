import serial
import time

# 打开树莓派串口（实际端口改，一般是/dev/ttyS0或/dev/ttyAMA0）
ser = serial.Serial('/dev/serial0', 115200, timeout=1)

# 定义指令
GO_FRONT =    b'\x01\x00\x01\x2C\x00\x00\x00\x00\x00\x00'  # 前进
GO_BACK =     b'\x01\x01\x01\x2C\x00\x00\x00\x00\x00\x00'  # 后退
TURN_RIGHT =  b'\x01\x00\x00\x00\x00\x00\x00\x3C\x00\x00'  # 顺时针转
TURN_LEFT =   b'\x01\x04\x00\x00\x00\x00\x00\x3C\x00\x00'  # 逆时针转
STOP =        b'\x01\x00\x00\x00\x00\x00\x00\x00\x00\x00'  # 停止

# 发送指令测试
ser.write(GO_FRONT)   # 前进2秒
time.sleep(2)
ser.write(STOP)       # 停止
time.sleep(1)
ser.write(TURN_LEFT)  # 左转2秒
time.sleep(2)
ser.write(STOP)       # 停止

ser.close()