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

# ======================= Flask Webcam (Dual Cameras) =======================
app = Flask(__name__)

def open_camera(dev_index, width=640, height=480, fps=15):
    cap = cv2.VideoCapture(dev_index, cv2.CAP_V4L2)  # ใช้ V4L2 บน Linux/RPi
    if not cap.isOpened():
        print(f"[CAM] /dev/video{dev_index} open failed")
        return None
    # ลดแบนด์วิดธ์: MJPG + 640x480@15
    fourcc = cv2.VideoWriter_fourcc(*'MJPG')
    cap.set(cv2.CAP_PROP_FOURCC, fourcc)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH,  width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    cap.set(cv2.CAP_PROP_FPS, fps)
    # ทดสอบอ่าน 1 เฟรม
    ok, _ = cap.read()
    if not ok:
        print(f"[CAM] /dev/video{dev_index} read test failed")
        cap.release()
        return None
    print(f"[CAM] Using /dev/video{dev_index} ({width}x{height}@{fps}, MJPG)")
    return cap

# จากรายการอุปกรณ์ของคุณ:
# USB Cam #1 => /dev/video0 (stream), /dev/video1 (control)
# USB Cam #2 => /dev/video2 (stream), /dev/video3 (control)
camera1 = open_camera(0)  # กล้องตัวแรก
camera2 = open_camera(2)  # กล้องตัวที่สอง

def safe_read(cam, name="CAM"):
    """อ่านเฟรมพร้อม retry เล็กน้อย หากเฟล"""
    if cam is None:
        time.sleep(0.2)
        return False, None
    for _ in range(5):
        ok, frame = cam.read()
        if ok:
            return True, frame
        time.sleep(0.05)
    return False, None

def generate_frames(cam, name):
    while True:
        ok, frame = safe_read(cam, name)
        if not ok:
            time.sleep(0.1)
            continue
        ret, buf = cv2.imencode('.jpg', frame)
        if not ret:
            continue
        yield (b'--frame\r\n'
               b'Content-Type: image/jpeg\r\n\r\n' + buf.tobytes() + b'\r\n')

@app.route('/')
def index():
    return render_template_string("""
    <html>
      <head>
        <meta charset="utf-8">
        <title>Dual Cameras</title>
        <style>
          body { margin:0; background:black; font-family:system-ui, sans-serif; }
          .row { display:flex; gap:8px; padding:8px; flex-wrap:wrap; }
          .card { flex:1 1 48%; background:#111; border-radius:12px; padding:8px; }
          h2 { color:#fff; margin:6px 8px; font-weight:600; font-size:16px; }
          .warn { color:#ffb703; font-size:14px; margin:6px 8px; }
          img { width:100%; height:auto; border-radius:8px; display:block; }
        </style>
      </head>
      <body>
        <div class="row">
          <div class="card">
            <h2>Camera 1 (/dev/video0)</h2>
            {% if cam1_ok %}
              <img src="{{ url_for('video1') }}">
            {% else %}
              <div class="warn">ไม่พบหรือเปิด /dev/video0 ไม่ได้</div>
            {% endif %}
          </div>
          <div class="card">
            <h2>Camera 2 (/dev/video2)</h2>
            {% if cam2_ok %}
              <img src="{{ url_for('video2') }}">
            {% else %}
              <div class="warn">ไม่พบหรือเปิด /dev/video2 ไม่ได้</div>
            {% endif %}
          </div>
        </div>
      </body>
    </html>""", cam1_ok=(camera1 is not None), cam2_ok=(camera2 is not None))

@app.route('/video1')
def video1():
    return Response(generate_frames(camera1, "CAM1"),
                    mimetype='multipart/x-mixed-replace; boundary=frame')

@app.route('/video2')
def video2():
    return Response(generate_frames(camera2, "CAM2"),
                    mimetype='multipart/x-mixed-replace; boundary=frame')

def run_flask():
    # เปิดเว็บเซิร์ฟเวอร์ให้ดูสองกล้องพร้อมกัน
    app.run(host='0.0.0.0', port=5000, debug=False, use_reloader=False)

# ======================= Teleop Keyboard =======================
class TeleopKeyboard(Node):
    def __init__(self):
        super().__init__('teleop_keyboard')
        # DiffDrive (ESP32#1)
        self.pub_twist = self.create_publisher(Twist, 'cmd_vel', 10)

        # Aux (ESP32#2)
        self.pub_servo   = self.create_publisher(Int16, 'servo_cmd', 10)    # MG946R #1 (เดิม) -> "S:"
        self.pub_servo2  = self.create_publisher(Int16, 'servo2_cmd', 10)   # SG90       -> "S2:"
        self.pub_servo3  = self.create_publisher(Int16, 'servo3_cmd', 10)   # MG946R #2 (ใหม่) -> "S3:"
        self.pub_m20     = self.create_publisher(String, 'm20_cmd', 10)
        self.pub_yellow  = self.create_publisher(String, 'yellow_cmd', 10)

        # คงพารามิเตอร์เดิม…
        self.lin_speed = 0.3
        self.turn_speed = 1.0
        self.lin_min, self.lin_max   = 0.0, 1.5
        self.turn_min, self.turn_max = 0.2, 3.0

        # MG946R #1
        self.servo_angle = 90
        self.servo_step  = 10
        self._send_servo()

        # SG90
        self.servo2_angle = 90

        # MG946R #2 (ใหม่)
        self.servo3_angle = 90

        self.get_logger().info(
            "Teleop ready! Controls:\n"
            "  --- Diffdrive (ESP32#1) ---\n"
            "   w/s = Forward / Backward | a/d = Rotate L/R | space = Stop\n"
            "   +/- = Linear speed | </> = Turn speed\n\n"
            "  --- Servo1 MG946R (ESP32#2, เดิม) ---\n"
            "   [ / ] = -10° / +10° | c = 90°   (topic: servo_cmd -> S:<deg>)\n\n"
            "  --- Servo2 SG90 (ESP32#2) ---\n"
            "   p = 0° | o = 180°                (topic: servo2_cmd -> S2:<deg>)\n\n"
            "  --- Servo3 MG946R (ESP32#2, ใหม่) ---\n"
            "   z / x = -10° / +10° | v = 90°    (topic: servo3_cmd -> S3:<deg>)\n\n"
            "  --- M20 (ESP32#2) ---\n"
            "   j = ON , k = OFF\n\n"
            "  --- DC Yellow (ESP32#2) ---\n"
            "   u = RUN 1 second then auto-stop\n\n"
            "  --- Quit ---\n"
            "   q = Quit"
        )

    def _getch(self):
        fd = sys.stdin.fileno()
        old = termios.tcgetattr(fd)
        try:
            tty.setraw(fd)
            ch = sys.stdin.read(1)
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)
        return ch

    def _send_servo(self):
        msg = Int16()
        msg.data = int(max(0, min(180, self.servo_angle)))
        self.pub_servo.publish(msg)
        self.get_logger().info(f"Servo1 (MG946R) -> {msg.data}°")

    def _send_servo2(self, angle):
        msg = Int16()
        msg.data = int(max(0, min(180, angle)))
        self.pub_servo2.publish(msg)
        self.get_logger().info(f"[Servo2 SG90] -> {msg.data}°")

    def _send_servo3(self, angle):
        msg = Int16()
        msg.data = int(max(0, min(180, angle)))
        self.pub_servo3.publish(msg)
        self.get_logger().info(f"Servo3 (MG946R) -> {msg.data}°")

    def _publish_twist(self, vx, wz):
        msg = Twist()
        msg.linear.x = float(vx)
        msg.angular.z = float(wz)
        self.pub_twist.publish(msg)

    def loop(self):
        while rclpy.ok():
            key = self._getch()
            if not key:
                continue
            key = key.lower()

            # ---- DiffDrive ----
            if key == 'w':
                self._publish_twist(0.0, 0.0);  continue  # STOP
            elif key == ' ':
                self._publish_twist(self.lin_speed, 0.0);  continue  # Forward
            elif key == 's':
                self._publish_twist(-self.lin_speed, 0.0); continue  # Backward
            elif key == 'a':
                self._publish_twist(0.0, -self.turn_speed); continue  # Rotate Left
            elif key == 'd':
                self._publish_twist(0.0, self.turn_speed); continue # Rotate Right
            elif key == '+':
                self.lin_speed = min(self.lin_speed + 0.1, self.lin_max)
                self.get_logger().info(f"Linear speed: {self.lin_speed:.2f} m/s"); continue
            elif key == '-':
                self.lin_speed = max(self.lin_speed - 0.1, self.lin_min)
                self.get_logger().info(f"Linear speed: {self.lin_speed:.2f} m/s"); continue
            elif key == '>':
                self.turn_speed = min(self.turn_speed + 0.1, self.turn_max)
                self.get_logger().info(f"Turn speed: {self.turn_speed:.2f} rad/s"); continue
            elif key == '<':
                self.turn_speed = max(self.turn_speed - 0.1, self.turn_min)
                self.get_logger().info(f"Turn speed: {self.turn_speed:.2f} rad/s"); continue

            # ---- Servo1 (MG946R) ----
            elif key == '[':
                self.servo_angle = max(0, self.servo_angle - self.servo_step); self._send_servo(); continue
            elif key == ']':
                self.servo_angle = min(180, self.servo_angle + self.servo_step); self._send_servo(); continue
            elif key == 'c':
                self.servo_angle = 90; self._send_servo(); continue

            # ---- Servo2 (SG90) ----
            elif key == 'p':   # ไป 0°
                self.servo2_angle = 0;   self._send_servo2(self.servo2_angle); continue
            elif key == 'o':   # ไป 180°
                self.servo2_angle = 180; self._send_servo2(self.servo2_angle); continue

            # ---- Servo3 (MG946R ใหม่) ----
            elif key == 'z':   # -10°
                self.servo3_angle = max(0, self.servo3_angle - 10); self._send_servo3(self.servo3_angle); continue
            elif key == 'x':   # +10°
                self.servo3_angle = min(180, self.servo3_angle + 10); self._send_servo3(self.servo3_angle); continue
            elif key == 'v':   # 90°
                self.servo3_angle = 90; self._send_servo3(self.servo3_angle); continue

            # ---- M20 ----
            elif key == 'j':
                self.pub_m20.publish(String(data="ON"));  self.get_logger().info("[M20] -> ON");  continue
            elif key == 'k':
                self.pub_m20.publish(String(data="OFF")); self.get_logger().info("[M20] -> OFF"); continue

            # ---- DC Yellow (1s run then auto stop) ----
            elif key == 'u':
                self.pub_yellow.publish(String(data="RUN1S"))
                self.get_logger().info("[YELLOW] -> RUN 1s then stop"); continue

            elif key == 'q':
                self.get_logger().info("Exit teleop"); break


# ======================= DiffDrive Serial Node (ESP32#1) =======================
class DiffDriveSerial(Node):
    def __init__(self, port='/dev/ttyUSB1', baud=115200):
        super().__init__('diffdrive_serial')
        self.subscription = self.create_subscription(
            Twist, 'cmd_vel', self.listener_callback, QoSProfile(depth=10)
        )
        try:
            self.ser = serial.Serial(port, baud, timeout=1)
            self.get_logger().info(f"✅ Connected DiffDrive on {port}")
        except Exception as e:
            self.get_logger().error(f"❌ DiffDrive serial open failed on {port}: {e}")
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
        v_left  = (2*v - w*self.wheel_base) / 2.0
        v_right = (2*v + w*self.wheel_base) / 2.0
        pwm_left  = self.apply_deadzone(self.mps_to_pwm(v_left))
        pwm_right = self.apply_deadzone(self.mps_to_pwm(v_right))
        self.send_cmd(pwm_left, pwm_right)

    def send_cmd(self, left, right):
        cmd = f"L:{left} R:{right}\n"
        if self.ser:
            try:
                self.ser.write(cmd.encode('utf-8'))
            except Exception as e:
                self.get_logger().error(f"[DiffDrive] Serial write error: {e}")
        self.get_logger().info(f"[DiffDrive] ➡ {cmd.strip()}")


# ======================= Aux Serial Node (ESP32#2: Servo+M20+Yellow) =======================
class AuxSerialNode(Node):
    def __init__(self, port='/dev/ttyUSB0', baud=115200, yellow_pwm_default=200):
        super().__init__('aux_serial_node')
        self.yellow_pwm_default = int(max(0, min(255, yellow_pwm_default)))
        try:
            self.ser = serial.Serial(port, baud, timeout=1)
            time.sleep(2)
            self.get_logger().info(f"✅ Connected Aux on {port}")
        except Exception as e:
            self.get_logger().error(f"❌ Aux serial open failed on {port}: {e}")
            self.ser = None

        self.sub_servo   = self.create_subscription(Int16,  'servo_cmd',   self.on_servo,   10)
        self.sub_servo2  = self.create_subscription(Int16,  'servo2_cmd',  self.on_servo2,  10)
        self.sub_servo3  = self.create_subscription(Int16,  'servo3_cmd',  self.on_servo3,  10)
        self.sub_m20     = self.create_subscription(String,  'm20_cmd',     self.on_m20,     10)
        self.sub_yellow  = self.create_subscription(String,  'yellow_cmd',  self.on_yellow,  10)

    def _write(self, text: str):
        if not self.ser:
            self.get_logger().error("Serial not ready"); return
        try:
            self.ser.write(text.encode('utf-8'))
        except Exception as e:
            self.get_logger().error(f"Aux serial write error: {e}")

    # MG946R #1 -> "S:<deg>"
    def on_servo(self, msg: Int16):
        angle = int(max(0, min(180, msg.data)))
        self._write(f"S:{angle}\n")
        self.get_logger().info(f"[Servo1 MG946R] ➡ S:{angle}")

    # SG90 -> "S2:<deg>"
    def on_servo2(self, msg: Int16):
        angle = int(max(0, min(180, msg.data)))
        self._write(f"S2:{angle}\n")
        self.get_logger().info(f"[Servo2 SG90] ➡ S2:{angle}")

    # MG946R #2 -> "S3:<deg>"
    def on_servo3(self, msg: Int16):
        angle = int(max(0, min(180, msg.data)))
        self._write(f"S3:{angle}\n")
        self.get_logger().info(f"[Servo3 MG946R] ➡ S3:{angle}")

    def on_m20(self, msg: String):
        val = msg.data.strip().upper()
        if val not in ("ON","OFF"):
            self.get_logger().warn(f"[M20] Unknown: {val}"); return
        self._write(f"M:{val}\n")
        self.get_logger().info(f"[M20] ➡ M:{val}")

    def _yellow_run_1s(self):
        # เดินหน้า 1 วินาที แล้วหยุดเอง
        pwm = self.yellow_pwm_default
        self._write(f"Y:{pwm}\n")
        self.get_logger().info(f"[YELLOW] ➡ Y:{pwm} (run)")
        time.sleep(1.0)
        self._write("Y:0\n")
        self.get_logger().info("[YELLOW] ➡ Y:0 (stop)")

    def on_yellow(self, msg: String):
        cmd = msg.data.strip().upper()
        if cmd == "RUN1S":
            threading.Thread(target=self._yellow_run_1s, daemon=True).start()
        else:
            self.get_logger().warn(f"[YELLOW] Unknown cmd: {cmd}")


# ======================= Main =======================
def main():
    rclpy.init()
    teleop   = TeleopKeyboard()
    dd_node  = DiffDriveSerial(port='/dev/ttyUSB1', baud=115200)  # ESP32#1
    aux_node = AuxSerialNode (port='/dev/ttyUSB0', baud=115200)   # ESP32#2

    t_flask  = threading.Thread(target=run_flask, daemon=True)
    t_teleop = threading.Thread(target=teleop.loop, daemon=True)
    t_flask.start()
    t_teleop.start()

    try:
        executor = rclpy.executors.MultiThreadedExecutor()
        executor.add_node(dd_node)
        executor.add_node(aux_node)
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        # ปล่อยกล้อง
        try:
            if camera1: camera1.release()
        except:
            pass
        try:
            if camera2: camera2.release()
        except:
            pass
        teleop.destroy_node()
        dd_node.destroy_node()
        aux_node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
