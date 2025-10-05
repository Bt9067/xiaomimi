#!/usr/bin/env python3
import sys, termios, tty
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int16
import serial
import threading

STEP = 10
SERIAL_PORT = '/dev/ttyUSB0'   # เปลี่ยนตามพอร์ต ESP32 เซอร์โวของคุณ
SERIAL_BAUD = 115200

# ------------------- Keyboard Teleop Node -------------------
class TeleopServoKeyboard(Node):
    def __init__(self):
        super().__init__('teleop_servo_keyboard')
        self.pub = self.create_publisher(Int16, 'servo_cmd', 10)
        self.angle = 90
        self.send()

        self.get_logger().info(
            "Servo Teleop ready! Keys:\n"
            "  [  = -10°\n"
            "  ]  = +10°\n"
            "  c  = center (90°)\n"
            "  q  = quit"
        )

    def getch(self):
        fd = sys.stdin.fileno()
        old = termios.tcgetattr(fd)
        try:
            tty.setraw(fd)
            ch = sys.stdin.read(1)
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)
        return ch

    def send(self):
        msg = Int16()
        msg.data = max(0, min(180, int(self.angle)))
        self.pub.publish(msg)
        self.get_logger().info(f"Servo -> {msg.data}°")

    def loop(self):
        while rclpy.ok():
            k = self.getch().lower()
            if k == '[':
                self.angle = max(0, self.angle - STEP); self.send()
            elif k == ']':
                self.angle = min(180, self.angle + STEP); self.send()
            elif k == 'c':
                self.angle = 90; self.send()
            elif k == 'q':
                self.get_logger().info("Exit servo teleop"); break

# ------------------- Serial Node -------------------
class ServoSerialNode(Node):
    def __init__(self):
        super().__init__('servo_serial_node')

        try:
            self.ser = serial.Serial(SERIAL_PORT, SERIAL_BAUD, timeout=1)
            self.get_logger().info(f"✅ Connected to ESP32 servo at {SERIAL_PORT}")
        except Exception as e:
            self.get_logger().error(f"❌ Could not open serial port {SERIAL_PORT}: {e}")
            self.ser = None

        self.sub = self.create_subscription(
            Int16, 'servo_cmd', self.servo_callback, 10
        )
        self.get_logger().info("ServoSerialNode started, waiting for servo_cmd...")

    def servo_callback(self, msg: Int16):
        angle = int(max(0, min(180, msg.data)))
        cmd = f"SERVO:{angle}\n"   # <<<<<<<<<< ตรงโปรโตคอล ESP32
        if self.ser:
            try:
                self.ser.write(cmd.encode('utf-8'))
                self.get_logger().info(f"Sent to ESP32: {cmd.strip()}")
            except Exception as e:
                self.get_logger().error(f"Serial write failed: {e}")

# ------------------- Main -------------------
def main():
    rclpy.init()

    teleop_node = TeleopServoKeyboard()
    serial_node = ServoSerialNode()

    # ให้ serial node ทำงานใน thread แยก
    executor_thread = threading.Thread(
        target=rclpy.spin, args=(serial_node,), daemon=True
    )
    executor_thread.start()

    try:
        teleop_node.loop()  # รอ input จากคีย์บอร์ด
    finally:
        teleop_node.destroy_node()
        serial_node.destroy_node()
        rclpy.shutdown()

if __name__ == "_main_":
    main()