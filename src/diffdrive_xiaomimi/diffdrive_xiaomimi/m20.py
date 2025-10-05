#!/usr/bin/env python3
import serial
import sys, termios, tty, time

# ตั้งค่า Serial
SERIAL_PORT = "/dev/ttyUSB0"   # เปลี่ยนตามที่ ESP32 โผล่
BAUD_RATE = 115200
ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=1)
time.sleep(2)

def get_key():
    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    try:
        tty.setraw(sys.stdin.fileno())
        ch = sys.stdin.read(1)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
    return ch

def send_command(cmd):
    ser.write((cmd + "\n").encode("utf-8"))
    print("ส่ง:", cmd)

print("กด j = on | k = off | q = quit")

try:
    while True:
        key = get_key()
        if key == "j":
            send_command("ON")
        elif key == "k":
            send_command("OFF")
        elif key == "q":
            break

except KeyboardInterrupt:
    pass

ser.close()
print("Exiting teleop..")
