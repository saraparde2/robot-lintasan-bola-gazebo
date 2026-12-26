#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import sys
import termios
import tty
import select

class TeleopNode(Node):
    def __init__(self):
        super().__init__('teleop_node')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.get_logger().info(
            '\n--- Teleop Robot ---\n'
            'Tahan tombol untuk gerak, lepas untuk berhenti\n'
            'W: Maju  | S: Mundur\n'
            'A: Kiri  | D: Kanan\n'
            'Q: Keluar\n'
        )
        self.linear_speed  = 0.3
        self.angular_speed = 1.0
        self.run()

    def get_key(self, timeout=0.05):
        """Baca tombol dengan timeout — return None kalau tidak ada tombol ditekan."""
        fd = sys.stdin.fileno()
        old = termios.tcgetattr(fd)
        try:
            tty.setraw(fd)
            ready = select.select([sys.stdin], [], [], timeout)[0]
            if ready:
                return sys.stdin.read(1)
            return None  # tidak ada tombol = lepas
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)

    def run(self):
        twist = Twist()
        while rclpy.ok():
            key = self.get_key()

            twist.linear.x  = 0.0
            twist.angular.z = 0.0

            if key == 'q':
                break
            elif key == 'w':
                twist.linear.x  =  self.linear_speed
            elif key == 's':
                twist.linear.x  = -self.linear_speed
            elif key == 'a':
                twist.angular.z =  self.angular_speed
            elif key == 'd':
                twist.angular.z = -self.angular_speed
            # key == None → semua tetap 0.0 → robot berhenti

            self.pub.publish(twist)

def main():
    rclpy.init()
    TeleopNode()
    rclpy.shutdown()