#!/usr/bin/env python3

# ==========================================================
# LED CONTROLLER (UTS)
#
# Robot punya dua LED:
#   - LED BIRU  menyala saat robot TEPAT di TENGAH KOTAK BIRU
#   - LED HIJAU menyala saat robot TEPAT di TENGAH KOTAK HIJAU
# Sekali menyala, LED tetap menyala sampai finish. Robot TIDAK
# berhenti; LED dinyalakan sambil robot lewat.
#
# "Tepat di tengah kotak" = kotak memanjang searah sumbu SUMBU_KOTAK
# dunia (uts_waypoints.py, 'y' = kiri-kanan) dan robot lewat
# di sampingnya sambil bergerak searah sumbu itu, jadi robot di tengah
# kotak saat posisi robot (dari kamera atas) pada sumbu itu MELINTASI
# posisi pusat kotak, dengan jarak samping < jarak_samping.
# Hanya dihitung SAAT misi sudah sampai tahap kotak itu (dibaca dari
# /mission_status, contoh "13/15 menuju Lewat kotak biru"). Syarat
# tahap mencegah LED menyala karena kebetulan lewat garis yang sama.
#
# Keluaran:
#   /led/biru, /led/hijau  (std_msgs/Bool, 5 Hz) -> RViz, monitor
#   Gazebo: warna bola LED di robot diubah lewat layanan
#           /world/<world_name>/visual_config (gz.msgs.Visual)
# ==========================================================

import math
import subprocess
import threading
import time

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool, String

from robot_aku_control.uts_waypoints import KOTAK, SUMBU_KOTAK, WAYPOINTS

# warna saat MENYALA (r, g, b)
WARNA = {
    'biru': (0.1, 0.3, 1.0),
    'hijau': (0.0, 1.0, 0.2),
}


class LedController(Node):

    def __init__(self):
        super().__init__('led_controller')

        self.declare_parameter('world_name', 'arena_uts')
        self.world = self.get_parameter('world_name').value
        self.declare_parameter('jarak_samping', 0.30)
        self.jarak_samping = float(
            self.get_parameter('jarak_samping').value)
        self.s_lama = None
        self.indeks_aktif = 0

        nama = [w[0] for w in WAYPOINTS]
        # indeks titik misi di samping masing-masing kotak
        self.idx = {
            'biru': nama.index('Lewat kotak biru'),
            'hijau': nama.index('Lewat kotak hijau'),
        }
        self.nyala = {'biru': False, 'hijau': False}

        self.create_subscription(
            String, '/mission_status', self.status_cb, 10)
        self.create_subscription(
            PoseStamped, '/robot_pose_estimated', self.robot_cb, 10)
        self.pub = {
            'biru': self.create_publisher(Bool, '/led/biru', 10),
            'hijau': self.create_publisher(Bool, '/led/hijau', 10),
        }
        self.create_timer(0.2, self.publish)

        self.get_logger().info(
            "LED Controller Started | LED biru & hijau mati")

    # -------------------------------------------------------

    def status_cb(self, msg):
        if msg.data == 'SELESAI':
            self.indeks_aktif = len(WAYPOINTS)
            return
        try:
            self.indeks_aktif = int(msg.data.split('/')[0]) - 1
        except ValueError:
            pass

    def robot_cb(self, msg):
        rx = msg.pose.position.x
        ry = msg.pose.position.y
        # s = posisi di sepanjang kotak, d = posisi menyamping
        s, d = (rx, ry) if SUMBU_KOTAK == 'x' else (ry, rx)
        s_lama, self.s_lama = self.s_lama, s
        if s_lama is None:
            return
        for warna, (kx, ky) in KOTAK.items():
            ks, kd = (kx, ky) if SUMBU_KOTAK == 'x' else (ky, kx)
            if self.nyala[warna]:
                continue                  # sudah menyala -> tetap nyala
            if self.indeks_aktif < self.idx[warna]:
                continue                  # belum sampai tahap kotak ini
            if abs(d - kd) > self.jarak_samping:
                continue                  # tidak di samping kotak
            a = s_lama - ks
            b = s - ks
            if a == 0 or b == 0 or (a < 0) != (b < 0):
                # robot baru saja melintasi garis tengah kotak
                self.nyala[warna] = True
                self.get_logger().info(
                    f"Robot TEPAT di tengah kotak {warna} "
                    f"(robot {SUMBU_KOTAK}={s:.3f}, tengah kotak "
                    f"{SUMBU_KOTAK}={ks:.3f})"
                    f" -> LED {warna.upper()} MENYALA")
                threading.Thread(
                    target=self.gazebo_led, args=(warna,),
                    daemon=True).start()
                self.publish()            # kabari node lain segera

    def publish(self):
        for warna, pub in self.pub.items():
            m = Bool()
            m.data = self.nyala[warna]
            pub.publish(m)

    # -------------------------------------------------------

    def gazebo_led(self, warna):
        """Ubah warna bola LED di Gazebo jadi terang + bercahaya."""
        r, g, b = WARNA[warna]
        c = f'{{r: {r}, g: {g}, b: {b}, a: 1}}'
        mat = f'material: {{ambient: {c}, diffuse: {c}, emissive: {c}}}'
        link = f'led_{warna}'
        # nama visual hasil konversi URDF -> SDF (yang pertama yang biasa;
        # yang kedua cadangan kalau link LED tergabung ke base_link)
        target = [
            (f'{link}_visual', link),
            (f'base_link_fixed_joint_lump__{link}_visual', 'base_link'),
        ]
        layanan = f'/world/{self.world}/visual_config'
        for _ in range(3):        # kirim ulang supaya pasti diterima
            for vis, parent in target:
                req = f'name: "{vis}", parent_name: "{parent}", {mat}'
                try:
                    subprocess.run(
                        ['gz', 'service', '-s', layanan,
                         '--reqtype', 'gz.msgs.Visual',
                         '--reptype', 'gz.msgs.Boolean',
                         '--timeout', '1000', '--req', req],
                        stdout=subprocess.DEVNULL,
                        stderr=subprocess.DEVNULL, timeout=3)
                except (OSError, subprocess.TimeoutExpired) as e:
                    self.get_logger().warn(
                        f"Gagal menghubungi Gazebo untuk LED {warna}: {e}")
                    return
            time.sleep(1.0)


def main(args=None):
    rclpy.init(args=args)
    node = LedController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
