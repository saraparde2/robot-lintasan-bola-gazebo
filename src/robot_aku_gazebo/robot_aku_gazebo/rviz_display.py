#!/usr/bin/env python3

# ==========================================================
# RVIZ DISPLAY
#
# Menampilkan robot dan target di RViz sebagai marker,
# berdasarkan hasil estimasi kamera atas:
#   - /robot_pose_estimated -> silinder kuning + panah arah
#   - /target_pose          -> lempeng merah
#
# Dinding & obstacle ditampilkan oleh node world_markers
# (topic /world_markers), dan jalur A* ditampilkan RViz
# langsung dari topic /planned_path (display type: Path).
# Semua memakai frame 'map'.
# ==========================================================

import math

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool, Float32
from visualization_msgs.msg import Marker, MarkerArray


class RvizDisplay(Node):

    def __init__(self):

        super().__init__('rviz_display')

        self.robot_pose = None
        self.target_pose = None
        self.danger = False
        self.yaw_offset = 0.0

        self.create_subscription(
            PoseStamped,
            '/robot_pose_estimated',
            self.robot_cb,
            10
        )

        self.create_subscription(
            PoseStamped,
            '/target_pose',
            self.target_cb,
            10
        )

        self.create_subscription(
            Bool, '/danger', lambda m: setattr(self, 'danger', m.data), 10)
        self.create_subscription(
            Float32, '/yaw_offset',
            lambda m: setattr(self, 'yaw_offset', m.data), 10)

        self.pub = self.create_publisher(
            MarkerArray,
            '/rviz_markers',
            10
        )

        self.timer = self.create_timer(0.1, self.publish)

        self.get_logger().info("RViz Display Started")

    def robot_cb(self, msg):
        self.robot_pose = msg

    def target_cb(self, msg):
        self.target_pose = msg

    def publish(self):

        arr = MarkerArray()
        now = self.get_clock().now().to_msg()

        if self.robot_pose is not None:

            # badan robot: silinder kuning
            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = now
            m.ns = 'robot'
            m.id = 0
            m.type = Marker.CYLINDER
            m.action = Marker.ADD
            m.pose = self.robot_pose.pose
            m.pose.position.z = 0.06
            m.scale.x = 0.5
            m.scale.y = 0.5
            m.scale.z = 0.12
            if self.danger:
                m.color.r = 1.0
                m.color.g = 0.1
                m.color.b = 0.1
            else:
                m.color.r = 1.0
                m.color.g = 0.8
                m.color.b = 0.0
            m.color.a = 1.0
            arr.markers.append(m)

            # panah arah hadap robot
            a = Marker()
            a.header.frame_id = 'map'
            a.header.stamp = now
            a.ns = 'robot'
            a.id = 1
            a.type = Marker.ARROW
            a.action = Marker.ADD
            a.pose.position.x = self.robot_pose.pose.position.x
            a.pose.position.y = self.robot_pose.pose.position.y
            a.pose.position.z = 0.15
            qz = self.robot_pose.pose.orientation.z
            qw = self.robot_pose.pose.orientation.w
            yaw = math.atan2(2 * qz * qw, 1 - 2 * qz * qz) + self.yaw_offset
            a.pose.orientation.z = math.sin(yaw / 2.0)
            a.pose.orientation.w = math.cos(yaw / 2.0)
            a.scale.x = 0.45   # panjang
            a.scale.y = 0.06   # lebar
            a.scale.z = 0.06
            a.color.r = 0.0
            a.color.g = 1.0
            a.color.b = 0.0
            a.color.a = 1.0
            arr.markers.append(a)

        if self.target_pose is not None:

            t = Marker()
            t.header.frame_id = 'map'
            t.header.stamp = now
            t.ns = 'target'
            t.id = 2
            t.type = Marker.CUBE
            t.action = Marker.ADD
            t.pose.position.x = self.target_pose.pose.position.x
            t.pose.position.y = self.target_pose.pose.position.y
            t.pose.position.z = 0.02
            t.pose.orientation.w = 1.0
            t.scale.x = 0.3
            t.scale.y = 0.3
            t.scale.z = 0.04
            t.color.r = 1.0
            t.color.g = 0.1
            t.color.b = 0.1
            t.color.a = 1.0
            arr.markers.append(t)

        self.pub.publish(arr)


def main(args=None):

    rclpy.init(args=args)

    node = RvizDisplay()

    rclpy.spin(node)

    node.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()
