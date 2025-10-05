#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import serial
from rclpy.qos import QoSProfile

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

        self.wheel_radius = 0.03
        self.wheel_base = 0.18

    def listener_callback(self, msg: Twist):
        v = msg.linear.x
        w = msg.angular.z
        v_left = (2*v - w*self.wheel_base)/(2*self.wheel_radius)
        v_right = (2*v + w*self.wheel_base)/(2*self.wheel_radius)
        v_left = max(min(v_left,100), -100)
        v_right = max(min(v_right,100), -100)
        cmd = f"L:{v_left:.2f} R:{v_right:.2f}\n"
        if self.ser:
            self.ser.write(cmd.encode('utf-8'))
            self.get_logger().info(f"➡ Sent: {cmd.strip()}")

def main(args=None):
    rclpy.init(args=args)
    node = DiffDriveSerial()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("🛑 Shutting down")
    finally:
        if node.ser:
            node.ser.close()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
