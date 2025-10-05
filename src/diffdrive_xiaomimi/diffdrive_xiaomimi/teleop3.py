#!/usr/bin/env python3
import threading
import sys, termios, tty, time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from geometry_msgs.msg import Twist
from std_msgs.msg import Int16, String
import serial
from flask import Flask, Response, render_template_string
import cv2

# ----------------- Flask Webcam Setup -----------------
app = Flask(__name__)
camera = cv2.VideoCapture(0)

def generate_frames():
    while True:
        success, frame = camera.read()
        if not success:
            break
        ret, buffer = cv2.imencode('.jpg', frame)
        frame = buffer.tobytes()
        yield (b'--frame\r\n'
               b'Content-Type: image/jpeg\r\n\r\n' + frame + b'\r\n')

@app.route('/')
def index():
    return render_template_string("""
    <html>
        <body style="margin:0; background:black;">
            <img src="{{ url_for('video') }}" style="width:100vw; height:100vh; object-fit:cover;">
        </body>
    </html>
    """)

@app.route('/video')
def video():
    return Response(generate_frames(),
                    mimetype='multipart/x-mixed-replace; boundary=frame')

def run_flask():
    app.run(host='0.0.0.0', port=5000, debug=False, use_reloader=False)


# ----------------- Teleop Keyboard -----------------
class TeleopKeyboard(Node):
    def __init__(self):
        super().__init__('teleop_keyboard')
        self.pub_twist = self.create_publisher(Twist, 'cmd_vel', 10)
        self.pub_servo = self.create_publisher(Int16, 'servo_cmd', 10)
        self.pub_m20   = self.create_publisher(String, 'm20_cmd', 10)

        # ค่าเริ่มต้น
        self.speed = 0.3
        self.turn = 1.0
        self.servo_angle = 90
        self.step = 10
        self.send_servo()

        self.get_logger().info(
            "Teleop ready! Controls:\n"
            "  --- Diffdrive ---\n"
            "   w/s = Forward / Backward\n"
            "   a/d = Rotate Left / Right\n"
            "   space = Stop\n"
            "   +/- = Speed adjust\n\n"
            "  --- Servo ---\n"
            "   [ / ] = Servo -10° / +10°\n"
            "   c     = Servo center (90°)\n\n"
            "  --- Motor M20 ---\n"
            "   j = ON , k = OFF\n\n"
            "  --- Quit ---\n"
            "   q = Quit"
        )

    def getch(self):
        fd = sys.stdin.fileno()
        old_settings = termios.tcgetattr(fd)
        try:
            tty.setraw(fd)
            ch = sys.stdin.read(1)
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        return ch

    def send_servo(self):
        msg = Int16()
        msg.data = max(0, min(180, int(self.servo_angle)))
        self.pub_servo.publish(msg)
        self.get_logger().info(f"Servo -> {msg.data}°")

    def loop(self):
        while rclpy.ok():
            key = self.getch().lower()
            msg = Twist()

            # ---- Diffdrive ----
            if key == ' ':
                msg.linear.x = self.speed
            elif key == 's':
                msg.linear.x = -self.speed
            elif key == 'a':
                msg.angular.z = self.turn
            elif key == 'd':
                msg.angular.z = -self.turn
            elif key == 'w':
                msg.linear.x = 0.0
                msg.angular.z = 0.0
            elif key == '+':
                self.speed += 0.1
                self.get_logger().info(f"Speed increased: {self.speed:.2f} m/s")
                continue
            elif key == '-':
                self.speed = max(0.0, self.speed - 0.1)
                self.get_logger().info(f"Speed decreased: {self.speed:.2f} m/s")
                continue

            # ---- Servo ----
            elif key == '[':
                self.servo_angle = max(0, self.servo_angle - self.step); self.send_servo(); continue
            elif key == ']':
                self.servo_angle = min(180, self.servo_angle + self.step); self.send_servo(); continue
            elif key == 'c':
                self.servo_angle = 90; self.send_servo(); continue

            # ---- Motor M20 ----
            elif key == 'j':
                self.pub_m20.publish(String(data="ON"))
                self.get_logger().info("[M20] -> ON")
                continue
            elif key == 'k':
                self.pub_m20.publish(String(data="OFF"))
                self.get_logger().info("[M20] -> OFF")
                continue

            elif key == 'q':
                self.get_logger().info("Exit teleop"); break

            self.pub_twist.publish(msg)


# ----------------- DiffDrive Serial Node -----------------
class DiffDriveSerial(Node):
    def __init__(self):
        super().__init__('diffdrive_serial')
        self.subscription = self.create_subscription(
            Twist, 'cmd_vel', self.listener_callback, QoSProfile(depth=10)
        )
        try:
            self.ser = serial.Serial('/dev/ttyUSB1', 115200, timeout=1)  # ESP32 #2
            self.get_logger().info("✅ Connected to ESP32 (DiffDrive)")
        except Exception as e:
            self.get_logger().error(f"❌ Could not open serial port for DiffDrive: {e}")
            self.ser = None

        self.wheel_base = 0.18
        self.max_speed_m_s = 0.76
        self.max_pwm = 255

    def mps_to_pwm(self, vel_m_s):
        pwm = int((vel_m_s / self.max_speed_m_s) * self.max_pwm)
        return max(min(pwm, self.max_pwm), -self.max_pwm)

    def apply_deadzone(self, pwm, deadzone=30):
        if pwm > 0: return max(pwm, deadzone)
        if pwm < 0: return min(pwm, -deadzone)
        return 0

    def listener_callback(self, msg: Twist):
        v = msg.linear.x
        w = msg.angular.z
        v_left = (2*v - w*self.wheel_base) / 2.0
        v_right = (2*v + w*self.wheel_base) / 2.0
        pwm_left = self.apply_deadzone(self.mps_to_pwm(v_left))
        pwm_right = self.apply_deadzone(self.mps_to_pwm(v_right))
        self.send_cmd(pwm_left, pwm_right)

    def send_cmd(self, left, right):
        cmd = f"L:{left} R:{right}\n"
        if self.ser:
            self.ser.write(cmd.encode('utf-8'))
            self.get_logger().info(f"[DiffDrive] ➡ Sent {cmd.strip()}")


# ----------------- Servo + M20 Serial Node -----------------
class ServoM20SerialNode(Node):
    def __init__(self):
        super().__init__('servo_m20_serial_node')
        try:
            self.ser = serial.Serial('/dev/ttyUSB0', 115200, timeout=1)  # ESP32 #1
            self.get_logger().info("✅ Connected to ESP32 (Servo+M20)")
        except Exception as e:
            self.get_logger().error(f"❌ Could not open serial port for Servo+M20: {e}")
            self.ser = None

        self.sub_servo = self.create_subscription(Int16, 'servo_cmd', self.servo_callback, 10)
        self.sub_m20   = self.create_subscription(String, 'm20_cmd', self.m20_callback, 10)

    def servo_callback(self, msg):
        angle = msg.data
        cmd = f"S:{angle}\n"
        if self.ser:
            self.ser.write(cmd.encode('utf-8'))
            self.get_logger().info(f"[Servo] ➡ Sent {cmd.strip()}")

    def m20_callback(self, msg):
        cmd = f"M:{msg.data}\n"
        if self.ser:
            self.ser.write(cmd.encode('utf-8'))
            self.get_logger().info(f"[M20] ➡ Sent {cmd.strip()}")


# ----------------- Main -----------------
def main():
    rclpy.init()
    teleop_node = TeleopKeyboard()
    diffdrive_node = DiffDriveSerial()
    servo_m20_node = ServoM20SerialNode()

    t_flask = threading.Thread(target=run_flask, daemon=True)
    t_teleop = threading.Thread(target=teleop_node.loop)

    t_flask.start()
    t_teleop.start()

    try:
        executor = rclpy.executors.MultiThreadedExecutor()
        executor.add_node(diffdrive_node)
        executor.add_node(servo_m20_node)
        executor.spin()
    except KeyboardInterrupt:
        print("Shutting down nodes...")
    finally:
        teleop_node.destroy_node()
        diffdrive_node.destroy_node()
        servo_m20_node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()