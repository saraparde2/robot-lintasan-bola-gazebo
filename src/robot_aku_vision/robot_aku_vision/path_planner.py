#!/usr/bin/env python3

# ==========================================================
# PATH PLANNER v14
#
# - Costmap: zona terlarang (inflasi 0.28 m) untuk jalur A*,
#   + penalti tak terlihat di dekat dinding sehingga jalur
#   yang dipilih cepat SEKALIGUS menjauhi obstacle.
# - obs_dist: peta jarak tiap piksel ke obstacle TERDEKAT
#   (badan robot & marker sudah dibuang lebih dulu). Dipakai
#   sensor depan supaya TIDAK PERNAH salah lihat marker/roda
#   robot sendiri -> tidak ada lagi false alarm.
# - Sensor depan: cek beberapa titik "perasa" di depan robot
#   pada obs_dist. Kalau ada yang < 0.12 m dari obstacle ->
#   publish /front_blocked = True.
# - Tampilan: pita MARUN menempel obstacle (zona mundur),
#   garis biru jalur, busur merah saat obstacle di depan.
#   Digambar mengikuti laju kamera (mulus).
# ==========================================================

import math
import heapq

import cv2
import numpy as np

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Image
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from std_msgs.msg import Bool
from std_msgs.msg import Float32
from cv_bridge import CvBridge


class PathPlanner(Node):

    def __init__(self):

        super().__init__('path_planner')

        self.bridge = CvBridge()

        cv2.namedWindow("Path Planner", cv2.WINDOW_NORMAL)

        # ------ parameter kamera (samakan dengan pose_estimator) ------
        # Semua angka di bawah adalah parameter ROS. Default = arena lama
        # (my_world.sdf); arena UTS mengisinya lewat uts_nav.launch.py.
        P = self.param
        self.image_width = int(P('image_width', 1280))
        self.image_height = int(P('image_height', 960))
        self.horizontal_fov = float(P('horizontal_fov', 1.57))
        self.camera_height = float(P('camera_height', 3.0))
        cv2.resizeWindow(
            "Path Planner",
            int(800 * self.image_width / self.image_height), 800)

        # size_scale: skala ukuran robot dibanding robot asli (0.5 m).
        # Dipakai untuk jarak "perasa" sensor depan dan tampilan.
        self.s = float(P('size_scale', 1.0))

        # static_map: ingat obstacle yang tertutup lingkaran-buang robot,
        # supaya bola di samping robot tidak ikut terhapus dari peta.
        self.static_map = bool(P('static_map', False))
        self.occ_mem = None

        width_meter = (2.0 * self.camera_height
                       * math.tan(self.horizontal_fov / 2.0))
        self.scale = width_meter / self.image_width   # meter/pixel

        # ------ parameter costmap ------
        self.obstacle_threshold = 150   # piksel < ini = obstacle
        self.hard_radius_m = float(P('hard_radius_m', 0.28))   # zona terlarang utk jalur
        self.soft_margin_m = float(P('soft_margin_m', 0.30))   # zona penalti (tak digambar)
        self.penalty_weight = 6.0

        # buang SELURUH badan+roda+marker robot
        self.robot_mask_radius_m = float(P('robot_mask_radius_m', 0.42))
        self.target_mask_radius_m = float(P('target_mask_radius_m', 0.24))

        # sensor depan
        self.front_clear_m = float(P('front_clear_m', 0.09))   # jarak aman minimum di depan

        self.cell_px = int(P('cell_px', 8))
        self.cell_m = self.cell_px * self.scale
        self.replan_period = 0.5

        # ------ state ------
        self.latest_frame = None
        self.robot_px = None
        self.target_px = None
        self.robot_yaw = 0.0
        self.yaw_offset = 0.0
        self.frame_count = 0
        self.danger_count = 0
        self.danger_now = False
        self.obs_dist = None      # peta jarak ke obstacle (piksel)
        self.viz_band = None
        self.viz_px_path = None

        # ------ komunikasi ------
        self.create_subscription(
            Image, "/overhead_camera/image_raw", self.image_callback, 10)
        self.create_subscription(
            PoseStamped, "/robot_pose_estimated", self.robot_callback, 10)
        self.create_subscription(
            PoseStamped, "/target_pose", self.goal_callback, 10)
        self.create_subscription(
            Float32, "/yaw_offset",
            lambda m: setattr(self, 'yaw_offset', m.data), 10)

        self.path_pub = self.create_publisher(Path, "/planned_path", 10)
        self.danger_pub = self.create_publisher(Bool, "/front_blocked", 10)

        self.timer = self.create_timer(self.replan_period, self.plan)

        self.get_logger().info(
            f"Path Planner v14 Started | hard={self.hard_radius_m} m | "
            f"cell={self.cell_m:.3f} m")

    def param(self, name, default):
        self.declare_parameter(name, default)
        return self.get_parameter(name).value

    # ------------------ konversi koordinat ------------------

    def world_to_px(self, wx, wy):
        px = self.image_width / 2.0 - wy / self.scale
        py = self.image_height / 2.0 - wx / self.scale
        return int(px), int(py)

    def px_to_world(self, px, py):
        wx = (self.image_height / 2.0 - py) * self.scale
        wy = (self.image_width / 2.0 - px) * self.scale
        return wx, wy

    # ------------------ callback ------------------

    def robot_callback(self, msg):
        self.robot_px = self.world_to_px(
            msg.pose.position.x, msg.pose.position.y)
        qz = msg.pose.orientation.z
        qw = msg.pose.orientation.w
        self.robot_yaw = math.atan2(2 * qz * qw, 1 - 2 * qz * qz)

    def goal_callback(self, msg):
        baru = self.world_to_px(
            msg.pose.position.x, msg.pose.position.y)
        pindah = (self.target_px is None or math.hypot(
            baru[0] - self.target_px[0],
            baru[1] - self.target_px[1]) * self.scale > 0.15 * self.s)
        self.target_px = baru
        # target pindah (mis. mission_manager ganti gerbang) -> langsung
        # rencanakan ulang, tidak menunggu timer 0.5 detik
        if pindah:
            self.plan()

    def image_callback(self, msg):

        self.latest_frame = self.bridge.imgmsg_to_cv2(
            msg, desired_encoding='bgr8')

        # sensor + tampilan berjalan ~10x/detik
        self.frame_count += 1
        if self.frame_count % 3 != 0 or self.robot_px is None:
            return

        # ---------- SENSOR DEPAN (berbasis peta obs_dist) ----------
        # Titik "perasa" di depan robot dicek ke peta jarak obstacle.
        # Karena badan+marker robot sudah dibuang saat obs_dist dibuat,
        # sensor tak pernah salah lihat roda/marker sendiri.
        yaw = self.robot_yaw + self.yaw_offset
        hx = -math.sin(yaw)
        hy = -math.cos(yaw)

        mentah = False
        if self.obs_dist is not None:
            h, w = self.obs_dist.shape
            for maju in (0.46 * self.s, 0.54 * self.s):
                for geser in (-0.05 * self.s, 0.0, 0.05 * self.s):
                    fx = self.robot_px[0] + (maju * hx - geser * hy) / self.scale
                    fy = self.robot_px[1] + (maju * hy + geser * hx) / self.scale
                    ix, iy = int(fx), int(fy)
                    if 0 <= ix < w and 0 <= iy < h:
                        if self.obs_dist[iy, ix] * self.scale < self.front_clear_m:
                            mentah = True
                            break
                if mentah:
                    break

        self.danger_count = self.danger_count + 1 if mentah else 0
        self.danger_now = self.danger_count >= 4   # debounce 3x

        d = Bool()
        d.data = self.danger_now
        self.danger_pub.publish(d)

        # ---------- TAMPILAN (mulus) ----------
        vis = self.latest_frame.copy()

        if self.viz_band is not None:
            ov = vis.copy()
            ov[self.viz_band > 0] = (30, 0, 110)   # marun: zona mundur
            vis = cv2.addWeighted(ov, 0.35, vis, 0.65, 0)

        if self.viz_px_path:
            for i in range(len(self.viz_px_path) - 1):
                cv2.line(vis, self.viz_px_path[i],
                         self.viz_px_path[i + 1], (255, 0, 0), 3)
            for p in self.viz_px_path:
                cv2.circle(vis, p, 6, (0, 165, 255), -1)

        cv2.circle(vis, self.robot_px, 8, (0, 255, 0), -1)
        if self.target_px is not None:
            cv2.circle(vis, self.target_px, 8, (0, 0, 255), -1)

        if self.danger_now:
            sudut = math.degrees(math.atan2(hy, hx))
            r = int(0.34 * self.s / self.scale)
            cv2.ellipse(vis, self.robot_px, (r, r), 0,
                        sudut - 60, sudut + 60, (0, 0, 255), 4)
            cv2.putText(vis, "OBSTACLE DI DEPAN!",
                        (self.robot_px[0] - 100, self.robot_px[1] - 60),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)

        cv2.imshow("Path Planner", vis)
        cv2.waitKey(1)

    # ------------------ costmap + peta jarak ------------------

    def build_costmap(self, frame):

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        occ = (gray < self.obstacle_threshold).astype(np.uint8) * 255

        r_robot = int(self.robot_mask_radius_m / self.scale)
        if self.static_map and self.robot_px is not None:
            # peta diingat: piksel di luar lingkaran robot diperbarui dari
            # kamera, piksel di dalamnya memakai ingatan terakhir
            luar = np.ones(occ.shape, np.uint8)
            cv2.circle(luar, self.robot_px, r_robot, 0, -1)
            if self.occ_mem is None:
                self.occ_mem = occ * luar
            else:
                self.occ_mem[luar == 1] = occ[luar == 1]
            occ = self.occ_mem.copy()
        elif self.robot_px is not None:
            cv2.circle(occ, self.robot_px, r_robot, 0, -1)
        r_target = int(self.target_mask_radius_m / self.scale)
        if self.target_px is not None and r_target > 0:
            cv2.circle(occ, self.target_px, r_target, 0, -1)

        # peta jarak tiap piksel ke obstacle terdekat (untuk sensor depan)
        free_full = (255 - occ).astype(np.uint8)
        self.obs_dist = cv2.distanceTransform(free_full, cv2.DIST_L2, 3)

        # pita zona-mundur untuk tampilan
        kd = 2 * int(0.08 * self.s / self.scale) + 1
        self.viz_band = cv2.dilate(
            occ, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (kd, kd)))

        # zona terlarang untuk jalur A*
        k = 2 * int(self.hard_radius_m / self.scale) + 1
        hard = cv2.dilate(
            occ, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k)))

        gw = self.image_width // self.cell_px
        gh = self.image_height // self.cell_px
        small = cv2.resize(hard, (gw, gh), interpolation=cv2.INTER_AREA)
        grid = (small > 20).astype(np.uint8)

        free = ((1 - grid) * 255).astype(np.uint8)
        dist = cv2.distanceTransform(free, cv2.DIST_L2, 3)

        return grid, dist

    def cell_penalty(self, dist, c):
        d = dist[c[1], c[0]]
        soft_cells = self.soft_margin_m / self.cell_m
        if d < soft_cells:
            return self.penalty_weight * (1.0 - d / soft_cells)
        return 0.0

    # ------------------ A* ------------------

    def nearest_free(self, grid, cell):
        gh, gw = grid.shape
        cx = min(max(cell[0], 0), gw - 1)
        cy = min(max(cell[1], 0), gh - 1)
        if grid[cy, cx] == 0:
            return (cx, cy)
        for radius in range(1, 25):
            best = None
            best_d = float('inf')
            for dy in range(-radius, radius + 1):
                for dx in range(-radius, radius + 1):
                    nx, ny = cx + dx, cy + dy
                    if 0 <= nx < gw and 0 <= ny < gh:
                        if grid[ny, nx] == 0:
                            d = dx * dx + dy * dy
                            if d < best_d:
                                best_d = d
                                best = (nx, ny)
            if best is not None:
                return best
        return None

    def astar(self, grid, dist, start, goal):

        gh, gw = grid.shape
        start = self.nearest_free(grid, start)
        goal = self.nearest_free(grid, goal)
        if start is None or goal is None:
            return None

        def h(c):
            return math.hypot(c[0] - goal[0], c[1] - goal[1])

        neighbors = [
            (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
            (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414)]

        open_set = [(h(start), 0.0, start)]
        came_from = {}
        g_score = {start: 0.0}
        closed = set()

        while open_set:
            _, g, current = heapq.heappop(open_set)
            if current == goal:
                path = [current]
                while current in came_from:
                    current = came_from[current]
                    path.append(current)
                path.reverse()
                return path
            if current in closed:
                continue
            closed.add(current)
            for dx, dy, step in neighbors:
                nb = (current[0] + dx, current[1] + dy)
                if not (0 <= nb[0] < gw and 0 <= nb[1] < gh):
                    continue
                if grid[nb[1], nb[0]] == 1:
                    continue
                ng = g + step * (1.0 + self.cell_penalty(dist, nb))
                if ng < g_score.get(nb, float('inf')):
                    g_score[nb] = ng
                    came_from[nb] = current
                    heapq.heappush(open_set, (ng + h(nb), ng, nb))
        return None

    # ------------------ penghalusan ------------------

    def line_safe(self, grid, dist, a, b):
        min_dist = 0.5 * (self.soft_margin_m / self.cell_m)
        n = int(max(abs(b[0] - a[0]), abs(b[1] - a[1]))) + 1
        for i in range(n + 1):
            t = i / max(n, 1)
            x = int(round(a[0] + (b[0] - a[0]) * t))
            y = int(round(a[1] + (b[1] - a[1]) * t))
            if grid[y, x] == 1:
                return False
            if dist[y, x] < min_dist:
                return False
        return True

    def smooth(self, grid, dist, path):
        if len(path) <= 2:
            return path
        result = [path[0]]
        i = 0
        while i < len(path) - 1:
            j = len(path) - 1
            while j > i + 1:
                if self.line_safe(grid, dist, path[i], path[j]):
                    break
                j -= 1
            result.append(path[j])
            i = j
        return result

    # ------------------ loop perencanaan ------------------

    def plan(self):

        if self.latest_frame is None:
            return
        if self.robot_px is None or self.target_px is None:
            return

        grid, dist = self.build_costmap(self.latest_frame)

        start = (self.robot_px[0] // self.cell_px,
                 self.robot_px[1] // self.cell_px)
        goal = (self.target_px[0] // self.cell_px,
                self.target_px[1] // self.cell_px)

        cell_path = self.astar(grid, dist, start, goal)

        path_msg = Path()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = "map"

        if cell_path is None:
            self.get_logger().warn(
                "Tidak ada jalur ke target (target mungkin terkurung)")
            self.path_pub.publish(path_msg)
            self.viz_px_path = None
            return

        cell_path = self.smooth(grid, dist, cell_path)

        px_path = []
        for (cx, cy) in cell_path:
            px = cx * self.cell_px + self.cell_px // 2
            py = cy * self.cell_px + self.cell_px // 2
            px_path.append((px, py))

        gh, gw = grid.shape
        goal_free = (0 <= goal[0] < gw and 0 <= goal[1] < gh
                     and grid[goal[1], goal[0]] == 0)
        if goal_free:
            px_path[-1] = self.target_px
        else:
            self.get_logger().warn(
                "Target menempel obstacle -> "
                "berhenti di titik aman terdekat")

        for (px, py) in px_path:
            wx, wy = self.px_to_world(px, py)
            ps = PoseStamped()
            ps.header = path_msg.header
            ps.pose.position.x = wx
            ps.pose.position.y = wy
            path_msg.poses.append(ps)

        self.path_pub.publish(path_msg)
        self.viz_px_path = px_path


def main(args=None):

    rclpy.init(args=args)

    node = PathPlanner()

    rclpy.spin(node)

    node.destroy_node()

    cv2.destroyAllWindows()

    rclpy.shutdown()


if __name__ == "__main__":
    main()
