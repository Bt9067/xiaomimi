#!/usr/bin/env python3
import threading
import sys, termios, tty, time, math, os, logging
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from rclpy.executors import MultiThreadedExecutor
from geometry_msgs.msg import Twist, Quaternion
from std_msgs.msg import Int16, String
from nav_msgs.msg import Odometry

try:
    from tf_transformations import quaternion_from_euler
except Exception:
    def quaternion_from_euler(roll, pitch, yaw):
        cr = math.cos(roll*0.5); sr = math.sin(roll*0.5)
        cp = math.cos(pitch*0.5); sp = math.sin(pitch*0.5)
        cy = math.cos(yaw*0.5); sy = math.sin(yaw*0.5)
        return (sr*cp*cy - cr*cp*cy + cr*cp*sy + sr*sp*sy,
                cr*sp*cy + sr*cp*cy + cr*cp*sy - sr*sp*sy,
                cr*cp*sy - sr*sp*cy + cr*sp*sy + sr*cp*sy,
                cr*cp*cy + sr*sp*sy - sr*cp*cy - cr*sp*sy)

import serial
from flask import Flask, Response, render_template_string, jsonify
import cv2
from threading import Lock

# ===================== ตั้งค่ากล้อง + ความละเอียด =====================
ODOM_CAM_INDEX = 0   # กล้อง Odom (คำนวณระยะ)
VIEW_CAM_INDEX = 2   # กล้อง View (ดูภาพทั่วไป)

ODOM_WIDTH, ODOM_HEIGHT, ODOM_FPS = 200, 100, 15
VIEW_WIDTH, VIEW_HEIGHT, VIEW_FPS = 200, 100, 15

# คุณภาพรูปในเว็บ (ปรับได้ 70–90; 85 = คมกำลังดี)
JPEG_QUALITY_ODOM = 85
JPEG_QUALITY_VIEW = 85

# อัตรา encode JPEG (ต่อกล้อง)
PUMP_FPS_ODOM = 15
PUMP_FPS_VIEW = 15

app = Flask(__name__)
shared = {"x": 0.0, "y": 0.0, "th": 0.0, "dist": 0.0, "dist_cm": 0.0}
shared_lock = Lock()

# ===================== Quiet Flask/Werkzeug =====================
def _silence_flask_logs(app):
    # ปิด logger ของแอป Flask เอง
    app.logger.disabled = True
    # กดระดับ werkzeug ให้แสดงเฉพาะ error
    try:
        wz = logging.getLogger('werkzeug')
        wz.setLevel(logging.ERROR)
        wz.propagate = False
        wz.handlers = []  # ตัด handler ออกเพื่อความเงียบ
    except Exception:
        pass
    # ปิด access log ของ WSGIRequestHandler
    try:
        import werkzeug.serving as wzsv
        class _QuietHandler(wzsv.WSGIRequestHandler):
            def log_request(self, *args, **kwargs):
                return
        wzsv.WSGIRequestHandler = _QuietHandler
    except Exception:
        pass

# ===================== กล้อง (low-latency + auto-reopen) =====================
def open_camera(dev_index, width=640, height=480, fps=15):
    cap = cv2.VideoCapture(int(dev_index), cv2.CAP_V4L2)
    if not cap.isOpened():
        print(f"[CAM] open failed on /dev/video{dev_index}")
        return None
    fourcc = cv2.VideoWriter_fourcc(*'MJPG')
    cap.set(cv2.CAP_PROP_FOURCC, fourcc)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH,  width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    cap.set(cv2.CAP_PROP_FPS, fps)
    try: cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    except: pass
    for _ in range(5): cap.read()  # flush
    ok, _ = cap.read()
    if not ok:
        print(f"[CAM] read test failed on /dev/video{dev_index}")
        cap.release(); return None
    print(f"[CAM] Using /dev/video{dev_index} ({width}x{height}@{fps}, MJPG)")
    return cap

class CameraReader:
    """อ่านเฟรมในเธรด เก็บ 'เฟรมล่าสุด' + รีโอเพนอัตโนมัติเมื่ออ่านพลาดต่อเนื่อง"""
    def __init__(self, dev_index, width, height, fps, name="CAM"):
        self.idx = int(dev_index)
        self.width, self.height, self.fps = width, height, fps
        self.name = name
        self.cap = open_camera(self.idx, self.width, self.height, self.fps)
        self.lock = Lock()
        self.frame = None
        self.running = True
        self.miss = 0
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def _reopen(self):
        try:
            if self.cap: self.cap.release()
        except: pass
        self.cap = open_camera(self.idx, self.width, self.height, self.fps)

    def _loop(self):
        while self.running:
            if self.cap is None:
                time.sleep(0.5)
                self._reopen()
                continue
            ok, fr = self.cap.read()
            if ok:
                self.miss = 0
                with self.lock: self.frame = fr
            else:
                self.miss += 1
                time.sleep(0.005)
                if self.miss >= 30:
                    print(f"[{self.name}] read miss x{self.miss} -> reopen")
                    self._reopen()
                    self.miss = 0

    def get(self):
        for _ in range(20):
            with self.lock:
                if self.frame is not None:
                    return True, self.frame
            time.sleep(0.01)
        return False, None

    def release(self):
        self.running = False
        try:
            if self.cap: self.cap.release()
        except: pass

# ===================== JPEG Snapshot Pump (encode ล่วงหน้า) =====================
class SnapshotPump:
    """ดึงเฟรมจาก CameraReader แล้ว encode -> เก็บเป็น JPEG ล่าสุด เพื่อลดแลคของเว็บ"""
    def __init__(self, reader: CameraReader, quality=85, target_fps=12, name="PUMP"):
        self.reader = reader
        self.quality = int(quality)
        self.period = 1.0 / float(max(1, target_fps))
        self.jpeg = None
        self.lock = Lock()
        self.running = True
        self.name = name
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def _loop(self):
        next_t = time.time()
        blank = cv2.imencode('.jpg', np.zeros((480,640,3), np.uint8))[1].tobytes()
        while self.running:
            ok, fr = self.reader.get()
            if ok:
                ok2, buf = cv2.imencode('.jpg', fr, [int(cv2.IMWRITE_JPEG_QUALITY), self.quality])
                data = buf.tobytes() if ok2 else blank
            else:
                data = blank
            with self.lock:
                self.jpeg = data
            # pace
            next_t += self.period
            time.sleep(max(0, next_t - time.time()))

    def latest(self):
        with self.lock:
            return self.jpeg

    def stop(self):
        self.running = False

# ========== สร้างผู้อ่านกล้อง + ปั๊ม JPEG ==========
camera_odom = CameraReader(ODOM_CAM_INDEX, ODOM_WIDTH, ODOM_HEIGHT, ODOM_FPS, name="ODOM")
camera_view = CameraReader(VIEW_CAM_INDEX, VIEW_WIDTH, VIEW_HEIGHT, VIEW_FPS, name="VIEW")

pump_odom = SnapshotPump(camera_odom, quality=JPEG_QUALITY_ODOM, target_fps=PUMP_FPS_ODOM, name="PUMP_ODOM")
pump_view = SnapshotPump(camera_view, quality=JPEG_QUALITY_VIEW, target_fps=PUMP_FPS_VIEW, name="PUMP_VIEW")

# ===================== หน้าเว็บ (Snapshot ไม่ต่อคิว -> ไม่แลค) =====================
@app.route('/')
def index():
    return render_template_string("""
    <html>
      <head>
        <meta charset="utf-8"><title>Dual Cameras + FlowOdom</title>
        <style>
          body { margin:0; background:#000; color:#eee; font-family:system-ui, sans-serif; }
          .row { display:flex; gap:8px; padding:8px; flex-wrap:wrap; }
          .card { flex:1 1 48%; background:#111; border-radius:12px; padding:8px; }
          h2 { margin:6px 8px; font-weight:600; font-size:16px; }
          img { width:100%; height:auto; border-radius:8px; display:block; }
          .hud {
            position: fixed; right: 12px; top: 12px;
            background: rgba(20,20,20,.85); border:1px solid #333;
            padding:10px 12px; border-radius:10px; font-size:14px;
          }
          .hud b { color:#9ae6b4; }
        </style>
      </head>
      <body>
        <div class="row">
          <div class="card">
            <h2>Odom Camera (/dev/video{{ odom_idx }})</h2>
            <img id="odom_img" src="/frame_odom.jpg?ts=0">
          </div>
          <div class="card">
            <h2>View Camera (/dev/video{{ view_idx }})</h2>
            <img id="view_img" src="/frame_view.jpg?ts=0">
          </div>
        </div>

        <div class="hud" id="hud">FlowOdom: <b>waiting…</b></div>
        <script>
          function startSnap(id, url, minIntervalMs){
            const img = document.getElementById(id);
            let nextAt = 0;
            function pump(){
              const now = performance.now();
              setTimeout(()=>{
                const stamp = performance.now();
                const onDone = () => { nextAt = performance.now() + minIntervalMs; pump(); };
                img.onload = onDone; img.onerror = onDone;
                img.src = url + '?ts=' + stamp; // bust cache
              }, Math.max(0, nextAt - now));
            }
            pump();
          }
          startSnap('odom_img','/frame_odom.jpg', 80);  // ~12 fps
          startSnap('view_img','/frame_view.jpg', 90);  // ~11 fps

          async function tick(){
            try{
              const r = await fetch('/stats.json', {cache:'no-store'});
              const j = await r.json();
              document.getElementById('hud').innerHTML =
                `<div><b>Live Odom</b></div>
                 <div>Distance: <b>${j.distance_cm.toFixed(1)} cm</b></div>
                 <div>x: ${j.x.toFixed(2)} m, y: ${j.y.toFixed(2)} m</div>
                 <div>yaw: ${j.theta_deg.toFixed(1)}°</div>`;
            }catch(e){}
          }
          setInterval(tick, 400); tick();
        </script>
      </body>
    </html>
    """, odom_idx=ODOM_CAM_INDEX, view_idx=VIEW_CAM_INDEX)

def _no_cache(resp: Response):
    resp.headers['Cache-Control'] = 'no-store, no-cache, must-revalidate, max-age=0'
    resp.headers['Pragma'] = 'no-cache'
    return resp

@app.route('/frame_odom.jpg')
def frame_odom_jpg():
    data = pump_odom.latest()
    if data is None: data = b''
    return _no_cache(Response(data, mimetype='image/jpeg', direct_passthrough=True))

@app.route('/frame_view.jpg')
def frame_view_jpg():
    data = pump_view.latest()
    if data is None: data = b''
    return _no_cache(Response(data, mimetype='image/jpeg', direct_passthrough=True))

@app.route('/cam_status')
def cam_status():
    return jsonify({
        "odom_idx": camera_odom.idx,
        "view_idx": camera_view.idx,
        "odom_has_frame": camera_odom.frame is not None,
        "view_has_frame": camera_view.frame is not None
    })

@app.route('/stats.json')
def stats_json():
    with shared_lock:
        return jsonify({
            "x": shared["x"],
            "y": shared["y"],
            "theta_deg": math.degrees(shared["th"]),
            "distance_cm": shared["dist_cm"]
        })

def run_flask():
    _silence_flask_logs(app)  # 🔕 เงียบ access log
    app.run(host='0.0.0.0', port=5000, debug=False, use_reloader=False, threaded=True)

# ======================= Keypress logger (พิมพ์เฉพาะตอนกด) =======================
def _now_hms():
    return time.strftime("%H:%M:%S")
def log_k(msg: str):
    print(f"[KEY {_now_hms()}] {msg}", flush=True)

# ======================= Teleop Keyboard =======================
class TeleopKeyboard(Node):
    def __init__(self):
        super().__init__('teleop_keyboard')
        self.pub_twist = self.create_publisher(Twist, 'cmd_vel', 10)
        self.pub_servo   = self.create_publisher(Int16, 'servo_cmd', 10)
        self.pub_servo2  = self.create_publisher(Int16, 'servo2_cmd', 10)
        self.pub_servo3  = self.create_publisher(Int16, 'servo3_cmd', 10)
        self.pub_m20     = self.create_publisher(String, 'm20_cmd', 10)
        self.pub_yellow  = self.create_publisher(String, 'yellow_cmd', 10)
        self.lin_speed = 0.3; self.turn_speed = 1.0
        self.lin_min, self.lin_max = 0.0, 1.5
        self.turn_min, self.turn_max = 0.2, 3.0
        self.servo_angle = 90; self.servo_step = 10; self._send_servo()
        self.servo2_angle = 90; self.servo3_angle = 90

    def _getch(self):
        fd = sys.stdin.fileno(); old = termios.tcgetattr(fd)
        try: tty.setraw(fd); ch = sys.stdin.read(1)
        finally: termios.tcsetattr(fd, termios.TCSADRAIN, old)
        return ch

    def _send_servo(self):
        msg = Int16(); msg.data = int(max(0, min(180, self.servo_angle)))
        self.pub_servo.publish(msg)

    def _send_servo2(self, angle):
        msg = Int16(); msg.data = int(max(0, min(180, angle)))
        self.pub_servo2.publish(msg)

    def _send_servo3(self, angle):
        msg = Int16(); msg.data = int(max(0, min(180, angle)))
        self.pub_servo3.publish(msg)

    def _publish_twist(self, vx, wz):
        msg = Twist(); msg.linear.x = float(vx); msg.angular.z = float(wz)
        self.pub_twist.publish(msg)

    def loop(self):
        while rclpy.ok():
            key = self._getch().lower() if sys.stdin.isatty() else ''
            if not key:
                continue

            if key == 'w':
                self._publish_twist(0.0, 0.0)
                log_k("STOP (vx=0.00, wz=0.00)")
                continue

            elif key == ' ':
                self._publish_twist(self.lin_speed, 0.0)
                log_k(f"FORWARD (vx={self.lin_speed:.2f}, wz=0.00)")
                continue

            elif key == 's':
                self._publish_twist(-self.lin_speed, 0.0)
                log_k(f"BACKWARD (vx={-self.lin_speed:.2f}, wz=0.00)")
                continue

            elif key == 'a':
                self._publish_twist(0.0, -self.turn_speed)
                log_k(f"TURN LEFT (vx=0.00, wz={-self.turn_speed:.2f})")
                continue

            elif key == 'd':
                self._publish_twist(0.0, self.turn_speed)
                log_k(f"TURN RIGHT (vx=0.00, wz={self.turn_speed:.2f})")
                continue

            elif key == '+':
                old = self.lin_speed
                self.lin_speed = min(self.lin_speed+0.1, self.lin_max)
                log_k(f"LIN SPEED ++ ({old:.2f} -> {self.lin_speed:.2f})")
                continue

            elif key == '-':
                old = self.lin_speed
                self.lin_speed = max(self.lin_speed-0.1, self.lin_min)
                log_k(f"LIN SPEED -- ({old:.2f} -> {self.lin_speed:.2f})")
                continue

            elif key == '>':
                old = self.turn_speed
                self.turn_speed = min(self.turn_speed+0.1, self.turn_max)
                log_k(f"TURN SPEED ++ ({old:.2f} -> {self.turn_speed:.2f})")
                continue

            elif key == '<':
                old = self.turn_speed
                self.turn_speed = max(self.turn_speed-0.1, self.turn_min)
                log_k(f"TURN SPEED -- ({old:.2f} -> {self.turn_speed:.2f})")
                continue

            # ----- Servo1 (main) -----
            elif key == '[':
                self.servo_angle = max(0, self.servo_angle-10); self._send_servo()
                log_k(f"SERVO1 [{self.servo_angle:3d}°] (-10)")
                continue
            elif key == ']':
                self.servo_angle = min(180, self.servo_angle+10); self._send_servo()
                log_k(f"SERVO1 [{self.servo_angle:3d}°] (+10)")
                continue
            elif key == 'c':
                self.servo_angle = 90; self._send_servo()
                log_k("SERVO1 -> 90° (center)")
                continue

            # ----- Micro servo (servo2) -----
            elif key == 'p':
                self._send_servo2(0)
                log_k("SERVO2 -> 0°")
                continue
            elif key == 'o':
                self._send_servo2(180)
                log_k("SERVO2 -> 180°")
                continue

            # ----- Servo3 -----
            elif key == 'z':
                self.servo3_angle = max(0, self.servo3_angle-10); self._send_servo3(self.servo3_angle)
                log_k(f"SERVO3 [{self.servo3_angle:3d}°] (-10)")
                continue
            elif key == 'x':
                self.servo3_angle = min(180, self.servo3_angle+10); self._send_servo3(self.servo3_angle)
                log_k(f"SERVO3 [{self.servo3_angle:3d}°] (+10)")
                continue
            elif key == 'v':
                self.servo3_angle = 90; self._send_servo3(self.servo3_angle)
                log_k("SERVO3 -> 90° (center)")
                continue

            # ----- M20 motor -----
            elif key == 'j':
                self.pub_m20.publish(String(data="ON"))
                log_k("M20 -> ON")
                continue
            elif key == 'k':
                self.pub_m20.publish(String(data="OFF"))
                log_k("M20 -> OFF")
                continue

            # ----- Yellow DC (run 1s) -----
            elif key == 'u':
                self.pub_yellow.publish(String(data="RUN1S"))
                log_k("YELLOW -> RUN 1s")
                continue

            elif key == 'q':
                log_k("QUIT")
                break

# ======================= DiffDrive / Aux =======================
class DiffDriveSerial(Node):
    def __init__(self, port='/dev/esp/drive', baud=115200):
        super().__init__('diffdrive_serial')
        # ลดระดับ log เพื่อไม่ให้รก
        try:
            from rclpy.logging import LoggingSeverity
            self.get_logger().set_level(LoggingSeverity.WARN)
        except Exception:
            pass

        self.subscription = self.create_subscription(Twist, 'cmd_vel', self.listener_callback, QoSProfile(depth=10))
        try:
            self.ser = serial.Serial(port, baud, timeout=1)
            self.get_logger().info(f"✅ Connected DiffDrive on {port}")
        except Exception as e:
            self.get_logger().error(f"❌ DiffDrive serial open failed on {port}: {e}")
            self.ser = None
        self.wheel_base = 0.18; self.max_speed_m_s = 0.76; self.max_pwm = 255

    def mps_to_pwm(self, vel_m_s):
        pwm = int((vel_m_s / self.max_speed_m_s) * self.max_pwm)
        return max(min(pwm, self.max_pwm), -self.max_pwm)

    def apply_deadzone(self, pwm, deadzone=30):
        if pwm > 0: return max(pwm, deadzone)
        if pwm < 0: return min(pwm, -deadzone)
        return 0

    def listener_callback(self, msg: Twist):
        v = msg.linear.x; w = msg.angular.z
        v_left  = (2*v - w*self.wheel_base) / 2.0
        v_right = (2*v + w*self.wheel_base) / 2.0
        pwm_left  = self.apply_deadzone(self.mps_to_pwm(v_left))
        pwm_right = self.apply_deadzone(self.mps_to_pwm(v_right))
        cmd = f"L:{pwm_left} R:{pwm_right}\n"
        if self.ser:
            try: self.ser.write(cmd.encode('utf-8'))
            except Exception as e: self.get_logger().error(f"[DiffDrive] Serial write error: {e}")
        # เปลี่ยนเป็น debug (จะไม่ขึ้นเพราะ set_level=WARN)
        self.get_logger().debug(f"[DiffDrive] -> {cmd.strip()}")

class AuxSerialNode(Node):
    def __init__(self, port='/dev/esp/servo', baud=115200, yellow_pwm_default=200):
        super().__init__('aux_serial_node')
        try:
            from rclpy.logging import LoggingSeverity
            self.get_logger().set_level(LoggingSeverity.WARN)
        except Exception:
            pass

        self.yellow_pwm_default = int(max(0, min(255, yellow_pwm_default)))
        try:
            self.ser = serial.Serial(port, baud, timeout=1); time.sleep(2)
            self.get_logger().info(f"✅ Connected Aux on {port}")
        except Exception as e:
            self.get_logger().error(f"❌ Aux serial open failed on {port}: {e}"); self.ser = None

        self.sub_servo   = self.create_subscription(Int16, 'servo_cmd',  self.on_servo,  10)
        self.sub_servo2  = self.create_subscription(Int16, 'servo2_cmd', self.on_servo2, 10)
        self.sub_servo3  = self.create_subscription(Int16, 'servo3_cmd', self.on_servo3, 10)
        self.sub_m20     = self.create_subscription(String, 'm20_cmd',    self.on_m20,   10)
        self.sub_yellow  = self.create_subscription(String, 'yellow_cmd', self.on_yellow,10)

    def _write(self, text: str):
        if not self.ser:
            self.get_logger().error("Serial not ready"); return
        try:
            self.ser.write(text.encode('utf-8'))
        except Exception as e:
            self.get_logger().error(f"Aux serial write error: {e}")

    def on_servo(self, msg: Int16):
        angle = int(max(0, min(180, msg.data))); self._write(f"S:{angle}\n")

    def on_servo2(self, msg: Int16):
        angle = int(max(0, min(180, msg.data))); self._write(f"S2:{angle}\n")

    def on_servo3(self, msg: Int16):
        angle = int(max(0, min(180, msg.data))); self._write(f"S3:{angle}\n")

    def on_m20(self, msg: String):
        val = msg.data.strip().upper()
        if val in ("ON","OFF"): self._write(f"M:{val}\n")

    def _yellow_run_1s(self):
        pwm = self.yellow_pwm_default
        self._write(f"Y:{pwm}\n")
        time.sleep(1.0)
        self._write("Y:0\n")

    def on_yellow(self, msg: String):
        if msg.data.strip().upper() == "RUN1S":
            threading.Thread(target=self._yellow_run_1s, daemon=True).start()

# ======================= FlowOdom =======================
class FlowOdom(Node):
    CALIB_FILE = "bev_calib.npz"
    ROBOT_YAW_IN_BEV_RAD = 0.0

    ECC_MIN_CC = 0.93
    PX_DEADZONE = 0.5
    THETA_DEADZONE_RAD = math.radians(0.2)
    MOTION_CONSEC_N = 2

    def __init__(self):
        super().__init__('flow_odom')
        self.enabled = False
        if not os.path.exists(self.CALIB_FILE):
            self.get_logger().warn(f"[FlowOdom] ไม่พบ {self.CALIB_FILE}"); return

        data = np.load(self.CALIB_FILE)
        self.H = data['H'].astype(np.float32)
        self.scale = float(data['scale'])
        self.Wpx = int(data['Wpx']); self.Hpx = int(data['Hpx'])
        self.rot90 = int(data['rot90']) if 'rot90' in data.files else 0
        self.src_w = int(data['src_w']) if 'src_w' in data.files else None
        self.src_h = int(data['src_h']) if 'src_h' in data.files else None

        self.reader = camera_odom
        if self.reader is None:
            self.get_logger().warn("[FlowOdom] กล้อง Odom ไม่พร้อม"); return

        self.roi = (int(self.Wpx*0.15), int(self.Hpx*0.15),
                    int(self.Wpx*0.70), int(self.Hpx*0.70))

        self.prev_gray = None
        self.x = self.y = self.th = 0.0
        self.s = 0.0
        self._consec_ok = 0
        self.H_use = None
        self.pub = self.create_publisher(Odometry, 'flow_odom', 10)
        self.timer = self.create_timer(1/30.0, self.step)
        self.enabled = True
        self.get_logger().info(f"[FlowOdom] Ready scale={self.scale} m/px BEV={self.Wpx}x{self.Hpx} rot={self.rot90}, calib_src=({self.src_w},{self.src_h})")

    def _apply_rot(self, frame):
        r = self.rot90 % 360
        if r == 90:  return cv2.rotate(frame, cv2.ROTATE_90_CLOCKWISE)
        if r == 180: return cv2.rotate(frame, cv2.ROTATE_180)
        if r == 270: return cv2.rotate(frame, cv2.ROTATE_90_COUNTERCLOCKWISE)
        if r in (1,2,3):
            return [frame,
                    cv2.rotate(frame, cv2.ROTATE_90_CLOCKWISE),
                    cv2.rotate(frame, cv2.ROTATE_180),
                    cv2.rotate(frame, cv2.ROTATE_90_COUNTERCLOCKWISE)][r]
        return frame

    def _prepare_H(self, frame_w, frame_h):
        if self.src_w and self.src_h and (self.src_w != frame_w or self.src_h != frame_h):
            kx = self.src_w / float(frame_w)
            ky = self.src_h / float(frame_h)
            S_up = np.array([[kx,0,0],[0,ky,0],[0,0,1]], dtype=np.float32)
            self.H_use = (self.H @ S_up).astype(np.float32)
            self.get_logger().info(f"[FlowOdom] Adjust H for input size {frame_w}x{frame_h} -> scale ({kx:.3f},{ky:.3f})")
        else:
            self.H_use = self.H.astype(np.float32)

    def warp_bev_gray(self, frame):
        frame = self._apply_rot(frame)
        if self.H_use is None:
            h, w = frame.shape[:2]
            self._prepare_H(w, h)
        bev = cv2.warpPerspective(frame, self.H_use, (self.Wpx, self.Hpx))
        gray = cv2.cvtColor(bev, cv2.COLOR_BGR2GRAY)
        gray = cv2.GaussianBlur(gray, (5,5), 0)
        x,y,w,h = self.roi
        return gray[y:y+h, x:x+w]

    def step(self):
        if not self.enabled: return
        ok, fr = self.reader.get()
        if not ok: return
        cur = self.warp_bev_gray(fr)

        if self.prev_gray is None:
            self.prev_gray = cur; return

        warp_mat = np.eye(2, 3, dtype=np.float32)
        criteria = (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, 1e-4)
        try:
            cc, warp_mat = cv2.findTransformECC(self.prev_gray, cur, warp_mat,
                                                cv2.MOTION_EUCLIDEAN, criteria, None, 1)
        except cv2.error:
            self.prev_gray = cur; self._consec_ok = 0; return

        cos_a = float(warp_mat[0,0]); sin_a = float(warp_mat[1,0])
        tx_px = float(warp_mat[0,2]); ty_px = float(warp_mat[1,2])
        dtheta = math.atan2(sin_a, cos_a)
        mag_px = math.hypot(tx_px, ty_px)

        motion_ok = (cc >= self.ECC_MIN_CC) and \
                    (mag_px >= self.PX_DEADZONE or abs(dtheta) >= self.THETA_DEADZONE_RAD)

        if not motion_ok:
            self._consec_ok = 0; self.prev_gray = cur; return
        else:
            self._consec_ok += 1
            if self._consec_ok < self.MOTION_CONSEC_N:
                self.prev_gray = cur; return
            self._consec_ok = 0

        dx_m = tx_px * self.scale
        dy_m = ty_px * self.scale
        c = math.cos(self.ROBOT_YAW_IN_BEV_RAD); s = math.sin(self.ROBOT_YAW_IN_BEV_RAD)
        fwd_m = c*dx_m + s*dy_m
        ds = fwd_m

        self.x += ds * math.cos(self.th)
        self.y += ds * math.sin(self.th)
        self.th += (-dtheta)
        self.s  += abs(ds)

        qx,qy,qz,qw = quaternion_from_euler(0,0,self.th)
        od = Odometry()
        od.header.stamp = self.get_clock().now().to_msg()
        od.header.frame_id = "odom_flow"; od.child_frame_id = "base_link"
        od.pose.pose.position.x = self.x; od.pose.pose.position.y = self.y
        od.pose.pose.orientation = Quaternion(x=float(qx), y=float(float(qy)), z=float(qz), w=float(qw))
        self.pub.publish(od)

        with shared_lock:
            shared["x"] = self.x
            shared["y"] = self.y
            shared["th"] = self.th
            shared["dist"] = self.s
            shared["dist_cm"] = self.s * 100.0

        self.prev_gray = cur

# ======================= Main =======================
def main():
    rclpy.init()
    teleop   = TeleopKeyboard()
    dd_node  = DiffDriveSerial(port='/dev/esp/drive', baud=115200)
    aux_node = AuxSerialNode (port='/dev/esp/servo', baud=115200)

    t_flask  = threading.Thread(target=run_flask, daemon=True)
    t_teleop = threading.Thread(target=teleop.loop,  daemon=True)
    t_flask.start(); t_teleop.start()

    flow_node = FlowOdom()

    try:
        executor = MultiThreadedExecutor()
        executor.add_node(dd_node); executor.add_node(aux_node); executor.add_node(teleop)
        if isinstance(flow_node, FlowOdom) and flow_node.enabled:
            executor.add_node(flow_node)
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        try: pump_odom.stop(); pump_view.stop()
        except: pass
        try: camera_odom.release()
        except: pass
        try: camera_view.release()
        except: pass
        teleop.destroy_node(); dd_node.destroy_node(); aux_node.destroy_node()
        if isinstance(flow_node, FlowOdom) and flow_node.enabled: flow_node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()