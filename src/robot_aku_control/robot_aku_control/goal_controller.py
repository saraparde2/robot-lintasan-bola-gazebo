#!/usr/bin/env python3

# ==========================================================
# GOAL CONTROLLER v21 - DITULIS ULANG, SEDERHANA
#
# Satu perilaku saja (sesuai konsep asli user):
#   1. PUTAR di tempat sampai menghadap waypoint aktif
#   2. MAJU lurus ke waypoint
#   3. Kalau melenceng, berhenti lalu PUTAR lagi
#   4. Waypoint terakhir tercapai -> DIAM sampai target pindah
#
# Tidak ada sensor reaktif, tidak ada mundur otomatis, tidak
# ada mode merayap. Keselamatan = jalur A* dari path_planner
# yang selalu menjaga jarak dari obstacle.
#
# Kalibrasi arah marker dilakukan SEKALI seumur hidup dan
# disimpan ke file (~/.robot_aku_yaw_offset). Restart tidak
# pernah membuat robot maju buta.
# ==========================================================

import math
import os

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import Twist
from nav_msgs.msg import Path
from std_msgs.msg import Float32
from std_msgs.msg import Bool


class GoalController(Node):

    def __init__(self):
        super().__init__('goal_controller')

        # ---------- parameter ----------
        # size_scale: skala ukuran robot dibanding robot asli (0.5 m).
        # Semua JARAK dan KECEPATAN MAJU dikali s; sudut tidak berubah.
        # Default 1.0 = perilaku lama persis.
        self.declare_parameter('size_scale', 1.0)
        self.s = s = float(self.get_parameter('size_scale').value)
        self.declare_parameter('speed', 0.28 * s)
        self.declare_parameter('rotate_enter', 0.60)
        self.declare_parameter('rotate_exit', 0.20)

        self.kp_angular = 2.0
        self.max_angular = 1.2
        self.speed = float(self.get_parameter('speed').value)  # kecepatan maju tetap

        # melenceng segini -> berhenti, putar
        self.rotate_enter = float(self.get_parameter('rotate_enter').value)
        # lurus segini -> boleh maju
        self.rotate_exit = float(self.get_parameter('rotate_exit').value)
        self.wp_tolerance = 0.15 * s   # waypoint antara tercapai
        self.stop_tolerance = 0.07 * s # waypoint TERAKHIR tercapai (tepat di atas marker)

        # ---------- state ----------
        self.robot_x = None
        self.robot_y = None
        self.yaw_raw = 0.0

        self.goal_x = None
        self.goal_y = None

        self.waypoints = []
        self.wp_index = 0

        self.mode = 'PUTAR'        # 'PUTAR' atau 'MAJU'
        self.hold = False          # sampai -> diam sampai target pindah
        self.turn_dir = 0.0        # histeresis arah putar (kasus ~180)

        # pengaman tambahan: mundur HANYA kalau path_planner
        # mengonfirmasi (dari PETA, bukan piksel) ada obstacle tepat
        # di depan. Karena dari peta, tidak ada mundur palsu di
        # area kosong -> robot tidak "gugup".
        self.front_blocked = False
        self.backup_until = None

        # ---------- kalibrasi offset arah marker ----------
        self.yaw_offset = 0.0
        self.calibrated = False
        self.calib_start = None
        self.calib_t0 = None
        self.calib_sin = 0.0
        self.calib_cos = 0.0
        self.calib_n = 0

        self.offset_file = os.path.expanduser('~/.robot_aku_yaw_offset')
        try:
            with open(self.offset_file) as f:
                self.yaw_offset = float(f.read().strip())
            self.calibrated = True
            self.get_logger().info(
                f"Offset dimuat dari file: "
                f"{math.degrees(self.yaw_offset):.1f} derajat "
                f"(hapus {self.offset_file} untuk kalibrasi ulang)")
        except (FileNotFoundError, ValueError):
            self.get_logger().info(
                "Belum ada offset tersimpan -> kalibrasi sekali "
                "(robot maju pelan sebentar)")

        # ---------- komunikasi ----------
        self.create_subscription(
            PoseStamped, '/robot_pose_estimated', self.robot_cb, 10)
        self.create_subscription(
            PoseStamped, '/target_pose', self.goal_cb, 10)
        self.create_subscription(
            Path, '/planned_path', self.path_cb, 10)
        self.create_subscription(
            Bool, '/front_blocked',
            lambda m: setattr(self, 'front_blocked', m.data), 10)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.offset_pub = self.create_publisher(Float32, '/yaw_offset', 10)

        self.timer = self.create_timer(0.05, self.loop)

        self.get_logger().info("Goal Controller v21 (sederhana) Started")

    # =======================================================

    def robot_cb(self, msg):
        self.robot_x = msg.pose.position.x
        self.robot_y = msg.pose.position.y
        qz = msg.pose.orientation.z
        qw = msg.pose.orientation.w
        self.yaw_raw = math.atan2(2 * qz * qw, 1 - 2 * qz * qz)

    def goal_cb(self, msg):
        if self.goal_x is not None:
            pindah = math.hypot(msg.pose.position.x - self.goal_x,
                                msg.pose.position.y - self.goal_y)
            if pindah > 0.15 * self.s:
                self.hold = False
                self.mode = 'PUTAR'
                self.waypoints = []       # buang jalur lama
                self.wp_index = 0
                self.front_blocked = False
                self.backup_until = None
        self.goal_x = msg.pose.position.x
        self.goal_y = msg.pose.position.y

    def path_cb(self, msg):
        self.waypoints = [(p.pose.position.x, p.pose.position.y)
                          for p in msg.poses]
        self.wp_index = 0

    @staticmethod
    def norm(a):
        while a > math.pi:
            a -= 2 * math.pi
        while a < -math.pi:
            a += 2 * math.pi
        return a

    # =======================================================

    def loop(self):

        if self.robot_x is None:
            return

        # kirim offset untuk tampilan (panah hijau dsb.)
        om = Float32()
        om.data = float(self.yaw_offset)
        self.offset_pub.publish(om)

        # ---------------- kalibrasi sekali ----------------
        if not self.calibrated:
            self.calibrate()
            return

        yaw = self.norm(self.yaw_raw + self.yaw_offset)
        cmd = Twist()

        # ---------------- diam di target ----------------
        if self.hold:
            self.cmd_pub.publish(cmd)
            return

        # ---------------- mundur singkat kalau depan terblokir ----------------
        now = self.get_clock().now()
        if self.backup_until is not None:
            if (self.backup_until - now).nanoseconds > 0:
                cmd.linear.x = -0.12 * self.s
                self.cmd_pub.publish(cmd)
                return
            self.backup_until = None

        # depan terkonfirmasi terblokir DARI PETA + sedang mode MAJU
        # -> mundur 0.8 detik lalu planner beri jalur baru
        if self.front_blocked and self.mode == 'MAJU' and not self.hold:
            self.backup_until = now + rclpy.duration.Duration(seconds=0.7)
            self.mode = 'PUTAR'
            self.get_logger().warn("Obstacle di depan -> mundur dulu")
            cmd.linear.x = -0.13 * self.s
            self.cmd_pub.publish(cmd)
            return

        # ---------------- butuh jalur ----------------
        if not self.waypoints:
            self.cmd_pub.publish(cmd)
            return

        # lewati waypoint antara yang sudah dekat
        while self.wp_index < len(self.waypoints) - 1:
            wx, wy = self.waypoints[self.wp_index]
            if math.hypot(wx - self.robot_x,
                          wy - self.robot_y) < self.wp_tolerance:
                self.wp_index += 1
            else:
                break

        wx, wy = self.waypoints[self.wp_index]
        dist_wp = math.hypot(wx - self.robot_x, wy - self.robot_y)
        terakhir = (self.wp_index == len(self.waypoints) - 1)

        # ---------------- sampai di ujung jalur ----------------
        if terakhir and dist_wp < self.stop_tolerance:
            self.cmd_pub.publish(cmd)
            self.hold = True
            self.get_logger().info(
                "Sampai di ujung jalur (diam menunggu target baru)")
            return

        # ---------------- putar dulu, baru maju ----------------
        desired = math.atan2(wy - self.robot_y, wx - self.robot_x)
        err = self.norm(desired - yaw)

        # histeresis arah putar untuk kasus ~180 derajat
        if abs(err) > 2.6 and self.turn_dir == 0.0:
            self.turn_dir = 1.0 if err >= 0 else -1.0
        if self.turn_dir != 0.0:
            if abs(err) < 1.0:
                self.turn_dir = 0.0
            else:
                err = self.turn_dir * abs(err)

        if self.mode == 'MAJU' and abs(err) > self.rotate_enter:
            self.mode = 'PUTAR'
        elif self.mode == 'PUTAR' and abs(err) < self.rotate_exit:
            self.mode = 'MAJU'

        if self.mode == 'PUTAR':
            cmd.angular.z = max(min(self.kp_angular * err,
                                    self.max_angular), -self.max_angular)
            cmd.linear.x = 0.0
        else:
            cmd.angular.z = max(min(self.kp_angular * err, 0.8), -0.8)
            cmd.linear.x = min(
                self.speed,
                (0.8 / self.s) * max(dist_wp, 0.12 * self.s))

        self.cmd_pub.publish(cmd)

        self.get_logger().info(
            f"{self.mode} | Robot ({self.robot_x:.2f},{self.robot_y:.2f}) "
            f"| WP {self.wp_index + 1}/{len(self.waypoints)} "
            f"| dWP={dist_wp:.2f} | err={math.degrees(err):.0f}")

    # =======================================================

    def calibrate(self):

        if self.calib_start is None:
            self.calib_start = (self.robot_x, self.robot_y)
            self.calib_t0 = self.get_clock().now()
            self.get_logger().info("Kalibrasi: maju pelan sebentar...")

        # robot kecil: jarak kalibrasi tidak diperkecil penuh supaya
        # arah gerak masih terukur jelas oleh kamera
        k = max(self.s, 0.5)
        cmd = Twist()
        cmd.linear.x = 0.10 * max(self.s, 0.4)
        self.cmd_pub.publish(cmd)

        self.calib_sin += math.sin(self.yaw_raw)
        self.calib_cos += math.cos(self.yaw_raw)
        self.calib_n += 1

        dx = self.robot_x - self.calib_start[0]
        dy = self.robot_y - self.calib_start[1]
        jarak = math.hypot(dx, dy)
        lama = (self.get_clock().now() - self.calib_t0).nanoseconds / 1e9

        if jarak >= 0.12 * k or lama > 2.5:

            self.cmd_pub.publish(Twist())

            if jarak >= 0.05 * k:
                arah = math.atan2(dy, dx)
                rata = math.atan2(self.calib_sin / self.calib_n,
                                  self.calib_cos / self.calib_n)
                self.yaw_offset = self.norm(arah - rata)
                self.get_logger().info(
                    f"Kalibrasi selesai: offset = "
                    f"{math.degrees(self.yaw_offset):.1f} derajat")
                try:
                    with open(self.offset_file, 'w') as f:
                        f.write(str(self.yaw_offset))
                    self.get_logger().info(
                        "Offset disimpan; restart berikutnya tanpa "
                        "kalibrasi")
                except OSError:
                    pass
            else:
                self.get_logger().warn(
                    "Kalibrasi gagal (robot tidak bergerak); offset=0")

            self.calibrated = True


def main(args=None):

    rclpy.init(args=args)

    node = GoalController()

    rclpy.spin(node)

    node.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()
