#!/usr/bin/env python3

# ==========================================================
# MISSION MANAGER (UTS)
#
# Mengatur urutan titik lintasan arena UTS:
#   start -> 3 gerbang kiri -> 4 gerbang atas -> 3 gerbang kanan
#   -> lewat kotak biru -> lewat kotak hijau -> berhenti di depan
#   3 bola biru.
#
# Node ini TIDAK menggerakkan robot. Ia hanya mengumumkan titik
# tujuan yang sedang aktif di /target_pose. Rantai lama tetap
# bekerja seperti biasa:
#   /target_pose -> path_planner (A*) -> /planned_path
#                -> goal_controller -> /cmd_vel
#
# Titik dianggap "dilewati" kalau robot sudah berada dalam
# radius reach_radius dari titik itu; lalu titik berikutnya
# diaktifkan. Titik terakhir tidak pernah diganti, sehingga
# goal_controller berhenti tepat di sana.
# ==========================================================

import math

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String

from robot_aku_control.uts_waypoints import WAYPOINTS


class MissionManager(Node):

    def __init__(self):
        super().__init__('mission_manager')

        self.declare_parameter('reach_radius', 0.30)
        self.reach_radius = float(
            self.get_parameter('reach_radius').value)
        self.declare_parameter('finish_radius', 0.10)
        self.finish_radius = float(
            self.get_parameter('finish_radius').value)

        self.waypoints = WAYPOINTS
        self.index = 0
        self.selesai = False
        self.t_mulai = None

        self.create_subscription(
            PoseStamped, '/robot_pose_estimated', self.robot_cb, 10)

        self.target_pub = self.create_publisher(
            PoseStamped, '/target_pose', 10)
        self.status_pub = self.create_publisher(
            String, '/mission_status', 10)

        self.timer = self.create_timer(0.2, self.publish_target)

        self.get_logger().info(
            f"Mission Manager Started | {len(self.waypoints)} titik | "
            f"radius lewat = {self.reach_radius} m")

    # -------------------------------------------------------

    def publish_target(self):
        nama, x, y = self.waypoints[self.index]

        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.orientation.w = 1.0
        self.target_pub.publish(msg)

        st = String()
        if self.selesai:
            st.data = 'SELESAI'
        else:
            st.data = (f"{self.index + 1}/{len(self.waypoints)} "
                       f"menuju {nama}")
        self.status_pub.publish(st)

    def robot_cb(self, msg):
        if self.selesai:
            return

        if self.t_mulai is None:
            self.t_mulai = self.get_clock().now()
            self.get_logger().info(
                f"Misi dimulai -> {self.waypoints[0][0]}")

        nama, x, y = self.waypoints[self.index]
        jarak = math.hypot(x - msg.pose.position.x,
                           y - msg.pose.position.y)
        terakhir = (self.index == len(self.waypoints) - 1)

        if terakhir:
            if jarak < self.finish_radius:
                self.selesai = True
                lama = (self.get_clock().now()
                        - self.t_mulai).nanoseconds / 1e9
                self.get_logger().info(
                    f"MISI SELESAI: robot berhenti di {nama} "
                    f"({lama:.0f} detik)")
            return

        if jarak < self.reach_radius:
            self.index += 1
            self.get_logger().info(
                f"[{self.index}/{len(self.waypoints)}] {nama} dilewati "
                f"-> {self.waypoints[self.index][0]}")
            self.publish_target()


def main(args=None):
    rclpy.init(args=args)
    node = MissionManager()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
