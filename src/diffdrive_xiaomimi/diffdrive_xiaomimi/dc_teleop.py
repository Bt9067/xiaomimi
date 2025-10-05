#!/usr/bin/env python3
import sys, termios, tty
import serial
import time

# ---------- Serial Config ----------
ser = serial.Serial('/dev/ttyUSB0', 115200, timeout=1)
time.sleep(2)  # รอ ESP32 reset

def send_cmd(cmd):
    ser.write((cmd + '\n').encode('utf-8'))
    print(f"Sent: {cmd}")
    while True:
        resp = ser.readline().decode().strip()
        if not resp:
            break
        print("ESP32:", resp)

# ---------- Keyboard Setup ----------
def get_key():
    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        ch = sys.stdin.read(1)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
    return ch

print("กด 'u' = Run 1 cycle (1s ON / 1s OFF), 'q' = quit")

try:
    while True:
        key = get_key()
        if key == 'u':
            send_cmd("RUN")
        elif key == 'q':
            print("Exit program")
            break

except KeyboardInterrupt:
    print("Exit")

finally:
    ser.close()
