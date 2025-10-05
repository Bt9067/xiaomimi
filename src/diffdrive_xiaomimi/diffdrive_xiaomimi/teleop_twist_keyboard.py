#!/usr/bin/env python3
import threading
import sys, select, termios, tty
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from geometry_msgs.msg import Twist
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

# ----------------- DiffDrive Serial Node -----------------
class DiffDriveSerial(Node):
    def __init__(self):
        super().__init__('diffdrive_serial')
        self.subscription = self.create_subscription(
            Twist,
            'cmd_vel',
            self.listener_callback,
            QoSProfile(depth=10)
        )
        try:
            self.ser = serial.Serial('/dev/ttyUSB0', 115200, timeout=1)
            self.get_logger().info("✅ Connected to ESP32")
        except Exception as e:
            self.get_logger().error(f"❌ Could not open serial port: {e}")
            self.ser = None

        # Robot parameters
        self.wheel_radius = 0.03
        self.wheel_base = 0.18

    def listener_callback(self, msg: Twist):
        v = msg.linear.x
        w = msg.angular.z

        v_left = (2*v - w*self.wheel_base) / (2*self.wheel_radius)
        v_right = (2*v + w*self.wheel_base) / (2*self.wheel_radius)

        # limit
        v_left = max(min(v_left, 100.0), -100.0)
        v_right = max(min(v_right, 100.0), -100.0)

        cmd = f"L:{v_left:.2f} R:{v_right:.2f}\n"
        if self.ser:
            self.ser.write(cmd.encode('utf-8'))
            self.get_logger().info(f"➡ Sent: {cmd.strip()}")

# ----------------- Teleop Keyboard Node -----------------
class TeleopNode(Node):
    def __init__(self):
        super().__init__('teleop_twist_keyboard')
        self.pub = self.create_publisher(Twist, 'cmd_vel', QoSProfile(depth=10))
        self.settings = termios.tcgetattr(sys.stdin)
        self.speed = 0.5
        self.turn = 1.0

    def getKey(self):
        tty.setraw(sys.stdin.fileno())
        select.select([sys.stdin], [], [], 0)
        key = sys.stdin.read(1)
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
        return key

    def run(self):
        moveBindings = {
            'i':(1,0),'o':(1,-1),'j':(0,1),'l':(0,-1),
            'u':(1,1),',':(-1,0),'.':(-1,1),'m':(-1,-1)
        }
        speedBindings={
            'q':(1.1,1.1),'z':(.9,.9),'w':(1.1,1),'x':(.9,1),'e':(1,1.1),'c':(1,.9)
        }
        status = 0

        print("Use keyboard to control the robot. CTRL-C to quit.")
        try:
            while True:
                key = self.getKey()
                x = y = z = th = 0
                if key in moveBindings:
                    x = moveBindings[key][0]
                    th = moveBindings[key][1]
                elif key in speedBindings:
                    self.speed *= speedBindings[key][0]
                    self.turn *= speedBindings[key][1]
                    print(f"Speed: {self.speed}, Turn: {self.turn}")
                    continue
                elif key == '\x03':
                    break

                twist = Twist()
                twist.linear.x = x * self.speed
                twist.linear.y = y * self.speed
                twist.linear.z = z * self.speed
                twist.angular.x = 0.0
                twist.angular.y = 0.0
                twist.angular.z = th * self.turn
                self.pub.publish(twist)
        except Exception as e:
            print(e)
        finally:
            twist = Twist()
            twist.linear.x = twist.linear.y = twist.linear.z = 0.0
            twist.angular.x = twist.angular.y = twist.angular.z = 0.0
            self.pub.publish(twist)
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)

# ----------------- Main -----------------
def main():
    rclpy.init()
    teleop_node = TeleopNode()
    diffdrive_node = DiffDriveSerial()

    t_flask = threading.Thread(target=run_flask)
    t_teleop = threading.Thread(target=teleop_node.run)

    t_flask.start()
    t_teleop.start()

    try:
        rclpy.spin(diffdrive_node)
    except KeyboardInterrupt:
        print("Shutting down nodes...")
    finally:
        teleop_node.destroy_node()
        diffdrive_node.destroy_node()
        rclpy.shutdown()
        t_flask.join()
        t_teleop.join()

if __name__ == "__main__":
    main()
