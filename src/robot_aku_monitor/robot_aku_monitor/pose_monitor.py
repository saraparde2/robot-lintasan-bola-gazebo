#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
import math

class PoseMonitor(Node):
    def __init__(self):
        super().__init__('pose_monitor')

        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.create_subscription(Imu,      '/imu',  self.imu_cb,  10)

        self.x = self.y = self.yaw = 0.0
        self.roll = self.pitch = 0.0

        self.create_timer(0.5, self.print_pose)
        self.get_logger().info('Pose Monitor started!')

    def odom_cb(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        siny = 2*(q.w*q.z + q.x*q.y)
        cosy = 1 - 2*(q.y**2 + q.z**2)
        self.yaw = math.degrees(math.atan2(siny, cosy))

    def imu_cb(self, msg):
        q = msg.orientation
        sinr = 2*(q.w*q.x + q.y*q.z)
        cosr = 1 - 2*(q.x**2 + q.y**2)
        self.roll = math.degrees(math.atan2(sinr, cosr))
        sinp = 2*(q.w*q.y - q.z*q.x)
        sinp = max(-1.0, min(1.0, sinp))
        self.pitch = math.degrees(math.asin(sinp))

    def print_pose(self):
        self.get_logger().info(
            f'\n=== POSE ROBOT ===\n'
            f'  Posisi : X={self.x:+.3f}m  Y={self.y:+.3f}m\n'
            f'  Heading: Yaw={self.yaw:+.1f}°\n'
            f'  IMU    : Roll={self.roll:+.1f}°  Pitch={self.pitch:+.1f}°\n'
        )

def main():
    rclpy.init()
    rclpy.spin(PoseMonitor())
    rclpy.shutdown()
