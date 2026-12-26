#!/usr/bin/env python3
# =============================================================
#  uts_nav.launch.py  -  navigasi otomatis ARENA UTS
#
#  Jalankan SETELAH uts_gazebo.launch.py:
#     ros2 launch robot_aku_gazebo uts_nav.launch.py
#
#   1) pose_estimator  : kamera atas -> /robot_pose_estimated
#   2) mission_manager : urutan gerbang -> /target_pose
#   3) path_planner    : A* di citra kamera atas -> /planned_path
#   4) goal_controller : ikuti jalur -> /cmd_vel
#   5) led_controller  : LED biru/hijau menyala saat robot di TENGAH kotaknya
#   6) led_snapshot    : foto KAMERA ATAS saat LED menyala -> ~/uts_screenshots
#
#  Semua angka penyetelan untuk robot kecil ada di sini.
# =============================================================

from launch import LaunchDescription
from launch_ros.actions import Node

# kamera atas (harus sama dengan arena_uts.sdf)
CAMERA = {
    'image_width': 720,        # gambar TEGAK (arena 150 x 300 cm)
    'image_height': 1280,
    'horizontal_fov': 0.8442,
    'camera_height': 2.0,
}

# robot UTS lebarnya 0.10 m; robot asli 0.50 m -> skala 0.2
SIZE_SCALE = 0.2

POSE_PARAMS = dict(CAMERA, robot_marker_height=0.046)

PLANNER_PARAMS = dict(
    CAMERA,
    size_scale=SIZE_SCALE,
    static_map=True,
    hard_radius_m=0.06,        # setengah lebar robot 0.05 + 1 cm
    soft_margin_m=0.05,
    robot_mask_radius_m=0.11,
    target_mask_radius_m=0.0,
    front_clear_m=0.02,
    cell_px=4,
)

CONTROLLER_PARAMS = dict(
    size_scale=SIZE_SCALE,
    speed=0.07,                # m/s
    rotate_enter=0.35,
    rotate_exit=0.10,
)

LED_PARAMS = dict(
    world_name='arena_uts',    # harus sama dengan <world name> di arena_uts.sdf
)

MISSION_PARAMS = dict(
    reach_radius=0.03,         # gerbang "dilewati" kalau < 3 cm dari tengah
    finish_radius=0.03,
)


def generate_launch_description():
    return LaunchDescription([

        Node(
            package='robot_aku_vision',
            executable='pose_estimator',
            name='pose_estimator',
            output='screen',
            parameters=[POSE_PARAMS],
        ),

        Node(
            package='robot_aku_control',
            executable='mission_manager',
            name='mission_manager',
            output='screen',
            parameters=[MISSION_PARAMS],
        ),

        Node(
            package='robot_aku_vision',
            executable='path_planner',
            name='path_planner',
            output='screen',
            parameters=[PLANNER_PARAMS],
        ),

        Node(
            package='robot_aku_control',
            executable='goal_controller',
            name='goal_controller',
            output='screen',
            parameters=[CONTROLLER_PARAMS],
        ),

        Node(
            package='robot_aku_control',
            executable='led_controller',
            name='led_controller',
            output='screen',
            parameters=[LED_PARAMS],
        ),

        Node(
            package='robot_aku_vision',
            executable='led_snapshot',
            name='led_snapshot',
            output='screen',
            parameters=[POSE_PARAMS],   # kamera atas + tinggi marker
        ),
    ])
