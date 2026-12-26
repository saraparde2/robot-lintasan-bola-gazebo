#!/usr/bin/env python3

# ==========================================================
# POSE ESTIMATOR (PERBAIKAN BUG YAW)
#
# Bug lama:
#   Posisi (x, y) dikonversi dari frame GAMBAR ke frame DUNIA:
#       world_x = (img_cy - cy) * scale
#       world_y = (img_cx - cx) * scale
#   ...tapi YAW dihitung langsung di frame GAMBAR:
#       yaw = atan2(dy, dx)      <-- frame piksel, sumbu y ke BAWAH
#
#   Akibatnya sudut yang terukur adalah "cermin" dari sudut
#   sebenarnya (yaw_terukur = -90° - yaw_sebenarnya).
#   Umpan balik kontroler jadi terbalik arah di sebagian sudut:
#   robot muter sedikit, error kelihatan makin besar, robot
#   balik lagi -> osilasi bolak-balik seperti yang kamu lihat.
#
# Perbaikan:
#   Vektor arah marker (p0 -> p1) ikut ditransform ke frame
#   dunia dulu, baru dihitung atan2-nya. Konsisten dengan
#   konversi posisi:
#       vektor piksel (dx, dy)  ->  vektor dunia (-dy, -dx)
#       yaw = atan2(-dx, -dy)
#
# Tambahan:
#   - Parameter 'yaw_offset_deg' (default 0). Kalau setelah
#     perbaikan panah hijau tidak menunjuk ke DEPAN robot
#     (kotak kamera hitam kecil), jalankan ulang dengan
#     offset 90 / -90 / 180.
#   - Panah HIJAU digambar dari tengah marker robot sesuai
#     yaw hasil estimasi, jadi gampang dicek dengan mata.
# ==========================================================

import math

import cv2

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Image
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float32
from cv_bridge import CvBridge


class PoseEstimator(Node):

    def __init__(self):

        super().__init__('pose_estimator')

        self.bridge = CvBridge()

        cv2.namedWindow(
            "Pose Estimation",
            cv2.WINDOW_NORMAL
        )

        # ukuran jendela ikut bentuk gambar kamera (tegak untuk arena
        # 150 x 300); hanya tampilan, tidak memengaruhi perhitungan

        # ===================================================
        # ArUco
        # ===================================================

        self.aruco_dict = cv2.aruco.Dictionary_get(
            cv2.aruco.DICT_4X4_50
        )

        self.parameters = cv2.aruco.DetectorParameters_create()

        self.parameters.adaptiveThreshWinSizeMin = 3
        self.parameters.adaptiveThreshWinSizeMax = 53
        self.parameters.adaptiveThreshWinSizeStep = 4
        self.parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.parameters.minMarkerPerimeterRate = 0.02
        self.parameters.adaptiveThreshConstant = 7
        self.parameters.minCornerDistanceRate = 0.03
        self.parameters.maxErroneousBitsInBorderRate = 0.5
        self.parameters.errorCorrectionRate = 0.8

        # ===================================================
        # Camera Parameter
        # ===================================================

        # Parameter ROS. Default = my_world.sdf (arena lama);
        # arena UTS mengisinya lewat uts_nav.launch.py.
        self.declare_parameter('image_width', 1280)
        self.declare_parameter('image_height', 960)
        self.declare_parameter('horizontal_fov', 1.57)
        self.declare_parameter('camera_height', 3.0)
        self.declare_parameter('robot_marker_height', 0.135)

        self.image_width = int(self.get_parameter('image_width').value)
        self.image_height = int(self.get_parameter('image_height').value)

        self.horizontal_fov = float(
            self.get_parameter('horizontal_fov').value)

        self.camera_height = float(
            self.get_parameter('camera_height').value)

        width_meter = (
            2.0
            * self.camera_height
            * math.tan(
                self.horizontal_fov / 2.0
            )
        )

        self.scale = width_meter / self.image_width

        tinggi_jendela = 800
        cv2.resizeWindow(
            "Pose Estimation",
            int(tinggi_jendela * self.image_width / self.image_height),
            tinggi_jendela)

        # koreksi paralaks: marker robot berada ~0.135 m di atas
        # lantai, sehingga tampak bergeser menjauh dari pusat gambar.
        # posisi sebenarnya = posisi tampak * (H - h) / H
        self.robot_height_factor = (
            (self.camera_height
             - float(self.get_parameter('robot_marker_height').value))
            / self.camera_height)

        self.get_logger().info(
            f"Scale = {self.scale:.6f} meter/pixel"
        )

        # ===================================================
        # Offset yaw marker (derajat)
        # Kalau panah hijau tidak menunjuk ke depan robot,
        # coba: ros2 run robot_aku_vision pose_estimator \
        #         --ros-args -p yaw_offset_deg:=90.0
        # (atau -90.0 / 180.0)
        # ===================================================

        # offset hasil kalibrasi otomatis dari goal_controller
        # (dipakai HANYA untuk tampilan panah; pose yang dipublish
        #  tetap mentah supaya kalibrasi controller tidak dobel)
        self.calib_offset = 0.0
        self.create_subscription(
            Float32, '/yaw_offset', self.offset_cb, 10)

        self.declare_parameter('yaw_offset_deg', 0.0)
        self.yaw_offset = math.radians(
            self.get_parameter('yaw_offset_deg').value
        )

        self.get_logger().info(
            f"yaw_offset = {math.degrees(self.yaw_offset):.1f} derajat"
        )

        # ===================================================
        # Subscriber
        # ===================================================

        self.subscription = self.create_subscription(
            Image,
            "/overhead_camera/image_raw",
            self.image_callback,
            10
        )

        # ===================================================
        # Publisher
        # ===================================================

        self.robot_pose_pub = self.create_publisher(
            PoseStamped,
            "/robot_pose_estimated",
            10
        )

        self.target_pose_pub = self.create_publisher(
            PoseStamped,
            "/target_pose",
            10
        )

        self.get_logger().info(
            "Pose Estimator Started (yaw fix)"
        )

    # =======================================================
    # Hitung yaw di FRAME DUNIA (bukan frame piksel)
    #
    # vektor piksel (dx, dy) -> vektor dunia (-dy, -dx)
    # =======================================================

    def offset_cb(self, msg):
        self.calib_offset = msg.data

    def marker_yaw_world(self, c):

        p0 = c[0]
        p1 = c[1]

        dx = p1[0] - p0[0]
        dy = p1[1] - p0[1]

        yaw = math.atan2(-dx, -dy) + self.yaw_offset

        # normalisasi ke [-pi, pi]
        while yaw > math.pi:
            yaw -= 2 * math.pi
        while yaw < -math.pi:
            yaw += 2 * math.pi

        return yaw

    def image_callback(self, msg):

        frame = self.bridge.imgmsg_to_cv2(
            msg,
            desired_encoding='bgr8'
        )

        corners, ids, rejected = cv2.aruco.detectMarkers(
            frame,
            self.aruco_dict,
            parameters=self.parameters
        )

        if ids is None:
            cv2.imshow("Pose Estimation", frame)
            cv2.waitKey(1)
            return

        cv2.aruco.drawDetectedMarkers(frame, corners, ids)

        robot_pose = None
        target_pose = None
        robot_center_px = None

        for i in range(len(ids)):

            marker_id = int(ids[i][0])

            c = corners[i][0]

            cx = c[:, 0].mean()
            cy = c[:, 1].mean()

            img_cx = self.image_width / 2.0
            img_cy = self.image_height / 2.0

            world_x = (img_cy - cy) * self.scale
            world_y = (img_cx - cx) * self.scale

            if marker_id == 0:

                yaw = self.marker_yaw_world(c)

                robot_pose = (world_x * self.robot_height_factor,
                              world_y * self.robot_height_factor,
                              yaw)
                robot_center_px = (int(cx), int(cy))

                cv2.putText(
                    frame,
                    "ROBOT",
                    (int(cx), int(cy) - 20),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.7,
                    (0,255,0),
                    2
                )

            elif marker_id == 1:
                target_pose = (world_x, world_y)

                cv2.putText(
                    frame,
                    "TARGET",
                    (int(cx), int(cy) - 20),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.7,
                    (0,0,255),
                    2
                )

        if robot_pose is not None:

            robot_msg = PoseStamped()
            robot_msg.header.stamp = self.get_clock().now().to_msg()
            robot_msg.header.frame_id = "map"
            robot_msg.pose.position.x = robot_pose[0]
            robot_msg.pose.position.y = robot_pose[1]
            robot_msg.pose.orientation.z = math.sin(robot_pose[2] / 2.0)
            robot_msg.pose.orientation.w = math.cos(robot_pose[2] / 2.0)
            self.robot_pose_pub.publish(robot_msg)

            cv2.putText(
                frame,
                f"Robot : ({robot_pose[0]:.2f},{robot_pose[1]:.2f}) "
                f"yaw={math.degrees(robot_pose[2] + self.calib_offset):.0f}",
                (10,30),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                (0,255,0),
                2
            )

            # ===============================================
            # PANAH VERIFIKASI ARAH (hijau)
            # Konversi arah dunia -> arah piksel:
            #   dunia (cos yaw, sin yaw) -> piksel (-sin yaw, -cos yaw)
            # Panah HARUS menunjuk ke DEPAN robot
            # (sisi kotak kamera hitam kecil).
            # ===============================================

            yaw = robot_pose[2] + self.calib_offset
            L = 70  # panjang panah (piksel)

            end_px = (
                int(robot_center_px[0] - L * math.sin(yaw)),
                int(robot_center_px[1] - L * math.cos(yaw))
            )

            cv2.arrowedLine(
                frame,
                robot_center_px,
                end_px,
                (0, 255, 0),
                3,
                tipLength=0.3
            )

        if target_pose is not None:

            target_msg = PoseStamped()
            target_msg.header.stamp = self.get_clock().now().to_msg()
            target_msg.header.frame_id = "map"
            target_msg.pose.position.x = target_pose[0]
            target_msg.pose.position.y = target_pose[1]
            self.target_pose_pub.publish(target_msg)

            cv2.putText(
                frame,
                f"Target: ({target_pose[0]:.2f},{target_pose[1]:.2f})",
                (10,60),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                (0,0,255),
                2
            )

        cv2.imshow("Pose Estimation", frame)
        cv2.waitKey(1)


def main(args=None):

    rclpy.init(args=args)

    node = PoseEstimator()

    rclpy.spin(node)

    node.destroy_node()

    cv2.destroyAllWindows()

    rclpy.shutdown()


if __name__ == "__main__":
    main()
