#!/usr/bin/env python3

# ==========================================================
# LED SNAPSHOT (UTS)  -  v9: foto dari KAMERA ATAS
#
# Mengambil foto OTOMATIS dari kamera atas (/overhead_camera/image_raw)
# saat LED di atap robot menyala:
#   - foto 1: robot di tengah kotak biru  (LED biru menyala)
#   - foto 2: robot di tengah kotak hijau (LED hijau menyala)
#
# led_controller menyalakan LED tepat saat robot sejajar tengah kotak.
# Gazebo butuh sedikit waktu untuk mengubah warna LED, jadi node ini
# memeriksa tiap gambar kamera atas: begitu LED di sekitar robot
# BENAR-BENAR terlihat menyala, foto langsung disimpan (biasanya
# < 0.5 detik, robot baru maju beberapa cm). Cadangan: kalau sampai
# `batas_waktu` detik LED belum terdeteksi, foto tetap diambil.
#
# Isi foto (lebar gambar kamera + 480 piksel):
#   - kiri : gambar penuh kamera atas, robot dilingkari kuning
#   - kanan: keterangan + ZOOM ke robot supaya LED di atap terlihat jelas
# Disimpan ke ~/uts_screenshots/. Setelah foto 2 tersimpan, folder itu
# langsung dibuka di aplikasi Files (parameter buka_folder).
# ==========================================================

import math
import os
import subprocess
import time

import cv2
import numpy as np

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Image
from std_msgs.msg import Bool
from cv_bridge import CvBridge

# rentang warna LED MENYALA dalam HSV OpenCV (H 0-180)
WARNA_HSV = {
    'biru': ((100, 120, 190), (125, 255, 255)),
    'hijau': ((50, 120, 190), (80, 255, 255)),
}


class LedSnapshot(Node):

    def __init__(self):
        super().__init__('led_snapshot')

        # kamera atas (harus sama dengan arena_uts.sdf / uts_nav.launch.py)
        self.declare_parameter('image_width', 1280)
        self.declare_parameter('image_height', 720)
        self.declare_parameter('horizontal_fov', 1.35)
        self.declare_parameter('camera_height', 2.0)
        self.declare_parameter('robot_marker_height', 0.046)

        self.declare_parameter('folder', '~/uts_screenshots')
        self.declare_parameter('batas_waktu', 2.0)    # detik
        self.declare_parameter('buka_folder', True)   # buka folder setelah foto 2
        self.declare_parameter('min_piksel', 6)       # piksel LED menyala
        self.declare_parameter('radius_cek', 0.085)   # m sekitar robot
        self.declare_parameter('zoom_radius', 0.15)   # m, area zoom

        g = lambda n: self.get_parameter(n).value
        self.w = int(g('image_width'))
        self.h = int(g('image_height'))
        cam_h = float(g('camera_height'))
        lebar_m = 2.0 * cam_h * math.tan(float(g('horizontal_fov')) / 2.0)
        self.scale = lebar_m / self.w                     # meter / piksel
        self.faktor = (cam_h - float(g('robot_marker_height'))) / cam_h
        self.folder = os.path.expanduser(g('folder'))
        self.batas_waktu = float(g('batas_waktu'))
        self.buka_folder = bool(g('buka_folder'))
        self.tersimpan = set()
        self.min_piksel = int(g('min_piksel'))
        self.radius_cek = float(g('radius_cek'))
        self.zoom_radius = float(g('zoom_radius'))
        os.makedirs(self.folder, exist_ok=True)

        self.bridge = CvBridge()
        self.msg_gambar = None       # gambar kamera atas terakhir
        self.robot = None            # (x, y) dunia
        self.nyala = {'biru': False, 'hijau': False}
        self.tunggu = {}             # warna -> waktu LED menyala
        self.nomor = {'biru': 1, 'hijau': 2}
        self.t_peringatan = 0.0

        self.create_subscription(
            Image, '/overhead_camera/image_raw', self.image_cb, 10)
        self.create_subscription(
            PoseStamped, '/robot_pose_estimated', self.pose_cb, 10)
        for warna in ('biru', 'hijau'):
            self.create_subscription(
                Bool, f'/led/{warna}',
                lambda m, w=warna: self.led_cb(w, m.data), 10)

        self.create_timer(0.1, self.cek)

        self.get_logger().info(
            f"LED Snapshot Started (kamera ATAS) | "
            f"foto disimpan di {self.folder}")

    # -------------------------------------------------------

    def led_cb(self, warna, nyala):
        if nyala and not self.nyala[warna]:
            self.nyala[warna] = True
            self.tunggu[warna] = time.time()
            self.get_logger().info(
                f"LED {warna} menyala -> foto begitu LED terlihat "
                f"di kamera atas")

    def pose_cb(self, msg):
        self.robot = (msg.pose.position.x, msg.pose.position.y)

    def image_cb(self, msg):
        self.msg_gambar = msg      # konversi hanya kalau perlu (hemat CPU)

    def ke_piksel(self, x, y):
        """Koordinat dunia (setinggi atap robot) -> piksel kamera atas.
        Kebalikan rumus di pose_estimator.py."""
        k = self.scale * self.faktor
        return (self.w / 2.0 - y / k, self.h / 2.0 - x / k)

    def piksel_led(self, img, warna):
        """Jumlah piksel warna LED menyala di sekitar robot."""
        px, py = self.ke_piksel(*self.robot)
        r = self.radius_cek / (self.scale * self.faktor)
        x0, x1 = int(max(px - r, 0)), int(min(px + r + 1, self.w))
        y0, y1 = int(max(py - r, 0)), int(min(py + r + 1, self.h))
        if x1 <= x0 or y1 <= y0:
            return 0
        hsv = cv2.cvtColor(img[y0:y1, x0:x1], cv2.COLOR_BGR2HSV)
        lo, hi = WARNA_HSV[warna]
        mask = cv2.inRange(hsv, np.array(lo), np.array(hi))
        yy, xx = np.mgrid[y0:y1, x0:x1]
        lingkar = (xx - px) ** 2 + (yy - py) ** 2 <= r * r
        return int(np.count_nonzero(mask[lingkar]))

    def cek(self):
        if not self.tunggu:
            return
        t = time.time()
        if self.msg_gambar is None or self.robot is None:
            if t - self.t_peringatan > 2.0:
                self.t_peringatan = t
                self.get_logger().warn(
                    "Belum ada gambar /overhead_camera/image_raw atau "
                    "pose robot, menunggu...")
            return
        img = self.bridge.imgmsg_to_cv2(self.msg_gambar, 'bgr8')
        for warna in list(self.tunggu):
            n = self.piksel_led(img, warna)
            lama = t - self.tunggu[warna]
            if n >= self.min_piksel:
                ket = f"LED terlihat menyala ({n} piksel, {lama:.1f} s)"
            elif lama >= self.batas_waktu:
                ket = (f"LED belum terdeteksi kamera ({n} piksel), "
                       f"foto diambil karena batas waktu")
            else:
                continue
            self.get_logger().info(ket)
            self.simpan(warna, img)
            del self.tunggu[warna]

    # -------------------------------------------------------

    def simpan(self, warna, img):
        atas = img.copy()
        px, py = self.ke_piksel(*self.robot)
        px, py = int(round(px)), int(round(py))
        rz = int(self.zoom_radius / (self.scale * self.faktor))

        # zoom ke robot (480 x 480)
        pad = cv2.copyMakeBorder(img, rz, rz, rz, rz,
                                 cv2.BORDER_CONSTANT, value=(40, 40, 40))
        crop = pad[py:py + 2 * rz, px:px + 2 * rz]
        zoom = cv2.resize(crop, (480, 480), interpolation=cv2.INTER_CUBIC)

        # lingkari robot di gambar penuh
        cv2.circle(atas, (px, py), rz, (0, 220, 255), 2, cv2.LINE_AA)

        # panel kanan: keterangan di atas, zoom di bawah
        panel = np.full((self.h, 480, 3), 30, np.uint8)
        baris = [
            (f"FOTO {self.nomor[warna]}", 1.1),
            (f"Robot di tengah kotak {warna}", 0.8),
            (f"LED {warna.upper()} MENYALA", 0.8),
            (time.strftime('%Y-%m-%d %H:%M:%S'), 0.7),
        ]
        for i, (t, sk) in enumerate(baris):
            self.tulis(panel, t, (20, 45 + i * 40), sk)
        y_zoom = min(230, self.h - 490)
        panel[y_zoom:y_zoom + 480] = zoom
        cv2.rectangle(panel, (0, y_zoom), (479, y_zoom + 479),
                      (0, 220, 255), 2)
        self.tulis(panel, 'ZOOM ROBOT (lihat LED di atap):',
                   (20, y_zoom - 15), 0.6)
        hasil = np.hstack([atas, panel])

        nama = (f"foto{self.nomor[warna]}_led_{warna}_"
                f"{time.strftime('%Y%m%d_%H%M%S')}.png")
        path = os.path.join(self.folder, nama)
        cv2.imwrite(path, hasil)
        self.get_logger().info(f"FOTO TERSIMPAN: {path}")
        self.tersimpan.add(warna)
        if self.buka_folder and self.tersimpan == {'biru', 'hijau'}:
            self.buka()

    def buka(self):
        """Buka folder foto di aplikasi Files (seperti
        `xdg-open ~/uts_screenshots`), tanpa menunggu."""
        try:
            subprocess.Popen(['xdg-open', self.folder],
                             stdout=subprocess.DEVNULL,
                             stderr=subprocess.DEVNULL)
            self.get_logger().info(
                f"Kedua foto selesai -> folder {self.folder} dibuka")
        except OSError as e:
            self.get_logger().warn(f"Gagal membuka folder: {e}")

    @staticmethod
    def tulis(img, teks, pos, skala):
        cv2.putText(img, teks, pos, cv2.FONT_HERSHEY_SIMPLEX,
                    skala, (0, 0, 0), 5, cv2.LINE_AA)
        cv2.putText(img, teks, pos, cv2.FONT_HERSHEY_SIMPLEX,
                    skala, (255, 255, 255), 2, cv2.LINE_AA)


def main(args=None):
    rclpy.init(args=args)
    node = LedSnapshot()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
