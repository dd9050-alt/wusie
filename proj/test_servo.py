"""
独立舵机控制测试脚本
只控制舵机，不涉及底盘(AGV)和机械臂运动学(myManipulator)。
直接复用 subsystems/Manipulator.py 里的 Servo 通信层。

运行:
    cd proj
    python3 test_servo.py
"""

import sys
import os
import time

sys.path.append(os.path.join(os.path.dirname(__file__), "subsystems"))

from Manipulator import Servo

UART_PORT = "/dev/ttyAMA4"
BAUD_RATE = 9600


def single_servo_demo(servo):
    print("1号舵机 -> 300 (1s)")
    servo.Angle_Ctrl([(1, 300)], 1000)
    time.sleep(1.2)
    print("1号舵机 -> 700 (1s)")
    servo.Angle_Ctrl([(1, 700)], 1000)
    time.sleep(1.2)
    print("1号舵机 -> 500 居中 (1s)")
    servo.Angle_Ctrl([(1, 500)], 1000)
    time.sleep(1.2)


def multi_servo_demo(servo):
    print("1,2,3号舵机同时 -> 500 (1s)")
    servo.Angle_Ctrl([(1, 500), (2, 500), (3, 500)], 1000)
    time.sleep(1.2)


def interactive_mode(servo):
    print("\n===== 交互模式 =====")
    print("格式: <id> <角度0-1000> <时间ms>   例如: 1 800 1000   (q退出)\n")
    while True:
        line = input("servo> ").strip()
        if line.lower() in ("q", "quit", "exit"):
            break
        try:
            parts = line.split()
            sid = int(parts[0])
            angle = int(parts[1])
            t_ms = int(parts[2]) if len(parts) > 2 else 1000
            servo.Angle_Ctrl([(sid, angle)], t_ms)
            print("已发送: id={}, angle={}, time={}ms".format(sid, angle, t_ms))
        except (ValueError, IndexError):
            print("格式错误，请输入: <id> <角度> <时间ms>")
        except Exception as e:
            print("发送失败:", e)


def main():
    servo = Servo(UART_PORT, BAUD_RATE)
    print("已打开舵机串口: {} @ {}".format(UART_PORT, BAUD_RATE))
    single_servo_demo(servo)
    # multi_servo_demo(servo)
    # interactive_mode(servo)


if __name__ == "__main__":
    main()
