#!/usr/bin/env python3

# ==========================================================
# UTS RVIZ DISPLAY
#
# Menampilkan arena UTS dan jalannya misi di RViz (frame 'map'):
#
#   /world_markers  (sekali, tetap) : lantai, dinding, bola
#                    hijau/merah/biru, balok start, kotak biru/hijau
#   /rviz_markers   (10 Hz)         : robot + panah arah + 2 LED, jejak
#                    lintasan robot, 13 titik misi (sudah dilewati /
#                    sedang dituju / belum), teks status
#
# Jalur A* ditampilkan RViz langsung dari /planned_path.
#
# Sumber data: /robot_pose_estimated (kamera atas), /target_pose,
# /mission_status (mission_manager), /yaw_offset (goal_controller),
# /led/biru dan /led/hijau (led_controller).
# ==========================================================

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy

from geometry_msgs.msg import Point, PoseStamped
from std_msgs.msg import Bool, Float32, String
from visualization_msgs.msg import Marker, MarkerArray

from robot_aku_gazebo.uts_layout import (
    ARENA_U, ARENA_V, WALL_T, WALL_H, BALL_R, BALLS, BOXES, WAYPOINTS)

ROBOT_RADIUS = 0.04
ROBOT_HEIGHT = 0.03
PLATE = 0.11


class UtsRvizDisplay(Node):

    def __init__(self):
        super().__init__('uts_rviz_display')

        self.robot_pose = None
        self.target = None
        self.yaw_offset = 0.0
        self.status = 'menunggu mission_manager'
        self.wp_index = 0
        self.selesai = False
        self.jejak = []
        self.led = {'biru': False, 'hijau': False}

        self.create_subscription(
            PoseStamped, '/robot_pose_estimated', self.robot_cb, 10)
        self.create_subscription(
            PoseStamped, '/target_pose', self.target_cb, 10)
        self.create_subscription(
            String, '/mission_status', self.status_cb, 10)
        self.create_subscription(
            Float32, '/yaw_offset',
            lambda m: setattr(self, 'yaw_offset', m.data), 10)
        self.create_subscription(
            Bool, '/led/biru',
            lambda m: self.led.__setitem__('biru', m.data), 10)
        self.create_subscription(
            Bool, '/led/hijau',
            lambda m: self.led.__setitem__('hijau', m.data), 10)

        qos = QoSProfile(depth=1)
        qos.durability = QoSDurabilityPolicy.TRANSIENT_LOCAL
        qos.reliability = QoSReliabilityPolicy.RELIABLE
        self.world_pub = self.create_publisher(
            MarkerArray, '/world_markers', qos)
        self.pub = self.create_publisher(MarkerArray, '/rviz_markers', 10)

        self.publish_world()
        self.create_timer(2.0, self.publish_world)
        self.create_timer(0.1, self.publish)

        self.get_logger().info(
            f"UTS RViz Display Started | {len(BALLS)} bola, "
            f"{len(BOXES)} balok, {len(WAYPOINTS)} titik misi")

    # ------------------ callback ------------------

    def robot_cb(self, msg):
        self.robot_pose = msg
        x = msg.pose.position.x
        y = msg.pose.position.y
        if (not self.jejak
                or math.hypot(x - self.jejak[-1][0],
                              y - self.jejak[-1][1]) > 0.005):
            self.jejak.append((x, y))
            if len(self.jejak) > 6000:
                self.jejak = self.jejak[-6000:]

    def target_cb(self, msg):
        self.target = (msg.pose.position.x, msg.pose.position.y)

    def status_cb(self, msg):
        # format dari mission_manager: "3/13 menuju Gerbang kiri 3"
        # atau "SELESAI"
        self.status = msg.data
        if msg.data == 'SELESAI':
            self.selesai = True
            self.wp_index = len(WAYPOINTS) - 1
            return
        try:
            self.wp_index = int(msg.data.split('/')[0]) - 1
            self.selesai = False
        except ValueError:
            pass

    # ------------------ pembuat marker ------------------

    def marker(self, ns, mid, mtype, x, y, z, sx, sy, sz, rgb, a=1.0,
               yaw=0.0):
        m = Marker()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = ns
        m.id = mid
        m.type = mtype
        m.action = Marker.ADD
        m.pose.position.x = float(x)
        m.pose.position.y = float(y)
        m.pose.position.z = float(z)
        m.pose.orientation.z = math.sin(yaw / 2.0)
        m.pose.orientation.w = math.cos(yaw / 2.0)
        m.scale.x = float(sx)
        m.scale.y = float(sy)
        m.scale.z = float(sz)
        m.color.r = float(rgb[0])
        m.color.g = float(rgb[1])
        m.color.b = float(rgb[2])
        m.color.a = float(a)
        return m

    # ------------------ arena (statis) ------------------

    def publish_world(self):
        arr = MarkerArray()
        # dunia: x = arah atas arena (ARENA_V), y = arah kiri (ARENA_U)
        hx = ARENA_V / 2.0
        hy = ARENA_U / 2.0
        abu = (0.25, 0.25, 0.25)

        arr.markers.append(self.marker(
            'lantai', 0, Marker.CUBE, 0, 0, -0.002,
            ARENA_V, ARENA_U, 0.002, (0.8, 0.8, 0.8)))

        dinding = [(hx, 0, WALL_T, ARENA_U), (-hx, 0, WALL_T, ARENA_U),
                   (0, hy, ARENA_V, WALL_T), (0, -hy, ARENA_V, WALL_T)]
        for i, (x, y, sx, sy) in enumerate(dinding):
            arr.markers.append(self.marker(
                'dinding', i, Marker.CUBE, x, y, WALL_H / 2.0,
                sx, sy, WALL_H, abu))

        for i, (nama, x, y, sx, sy, sz, rgb) in enumerate(BOXES):
            arr.markers.append(self.marker(
                'balok', i, Marker.CUBE, x, y, sz / 2.0, sx, sy, sz, rgb))

        d = 2.0 * BALL_R
        for i, (nama, x, y, rgb) in enumerate(BALLS):
            arr.markers.append(self.marker(
                'bola', i, Marker.SPHERE, x, y, BALL_R, d, d, d, rgb))

        self.world_pub.publish(arr)

    # ------------------ robot + misi (dinamis) ------------------

    def publish(self):
        arr = MarkerArray()

        # titik misi: hijau pudar = sudah dilewati, merah = sedang
        # dituju, oranye = belum
        for i, (nama, x, y) in enumerate(WAYPOINTS):
            if i < self.wp_index or self.selesai:
                rgb, a, r = (0.2, 0.7, 0.2), 0.5, 0.025
            elif i == self.wp_index:
                rgb, a, r = (1.0, 0.1, 0.1), 1.0, 0.04
            else:
                rgb, a, r = (1.0, 0.6, 0.0), 0.9, 0.025
            arr.markers.append(self.marker(
                'titik_misi', i, Marker.CYLINDER, x, y, 0.002,
                r, r, 0.004, rgb, a))

        # teks status di atas arena
        t = self.marker('status', 0, Marker.TEXT_VIEW_FACING,
                        ARENA_V / 2.0 + 0.15, 0, 0.1,
                        0.0, 0.0, 0.08, (1.0, 1.0, 1.0))
        t.text = ('Misi: ' + self.status + '   |   LED biru: '
                  + ('NYALA' if self.led['biru'] else 'mati')
                  + '   LED hijau: '
                  + ('NYALA' if self.led['hijau'] else 'mati'))
        arr.markers.append(t)

        # jejak lintasan robot
        if len(self.jejak) >= 2:
            j = self.marker('jejak', 0, Marker.LINE_STRIP, 0, 0, 0,
                            0.008, 0.0, 0.0, (0.9, 0.0, 0.9))
            for (x, y) in self.jejak:
                p = Point()
                p.x = float(x)
                p.y = float(y)
                p.z = 0.004
                j.points.append(p)
            arr.markers.append(j)

        if self.robot_pose is not None:
            x = self.robot_pose.pose.position.x
            y = self.robot_pose.pose.position.y
            qz = self.robot_pose.pose.orientation.z
            qw = self.robot_pose.pose.orientation.w
            yaw = (math.atan2(2 * qz * qw, 1 - 2 * qz * qz)
                   + self.yaw_offset)

            # badan (silinder kuning) + pelat marker + panah arah
            arr.markers.append(self.marker(
                'robot', 0, Marker.CYLINDER, x, y, 0.025,
                2 * ROBOT_RADIUS, 2 * ROBOT_RADIUS, ROBOT_HEIGHT,
                (1.0, 0.8, 0.0)))
            arr.markers.append(self.marker(
                'robot', 1, Marker.CUBE, x, y, 0.046,
                PLATE, PLATE, 0.002, (0.1, 0.1, 0.1), yaw=yaw))
            arr.markers.append(self.marker(
                'robot', 2, Marker.ARROW, x, y, 0.055,
                0.12, 0.02, 0.02, (0.0, 1.0, 0.0), yaw=yaw))

            # dua LED di atap robot (dibesarkan supaya jelas di RViz):
            # biru di kiri-belakang, hijau di kanan-belakang (sama
            # dengan robot_uts.urdf.xacro: di belakang pelat marker)
            led_warna = {'biru': (0.1, 0.3, 1.0), 'hijau': (0.0, 1.0, 0.2)}
            for i, (warna, geser) in enumerate((('biru', 0.025),
                                                ('hijau', -0.025))):
                lx = x - 0.064 * math.cos(yaw) - geser * math.sin(yaw)
                ly = y - 0.064 * math.sin(yaw) + geser * math.cos(yaw)
                rgb = led_warna[warna]
                if self.led[warna]:
                    d, a = 0.035, 1.0
                else:
                    rgb = tuple(0.25 * c for c in rgb)
                    d, a = 0.02, 1.0
                arr.markers.append(self.marker(
                    'led', i, Marker.SPHERE, lx, ly, 0.07,
                    d, d, d, rgb, a))

        self.pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = UtsRvizDisplay()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
