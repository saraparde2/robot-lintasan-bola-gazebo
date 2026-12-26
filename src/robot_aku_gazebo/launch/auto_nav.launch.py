#!/usr/bin/env python3
# =============================================================
#  auto_nav.launch.py  —  MODE OTOMATIS (navigasi ke target ArUco)
#  Taruh di PC: .../robot_ws/src/robot_aku_gazebo/launch/auto_nav.launch.py
#
#  Jalankan SETELAH gazebo.launch.py dan cloud_bridge.launch.py:
#     ros2 launch robot_aku_gazebo auto_nav.launch.py
#
#  Isi (rantai mode otomatis):
#   1) pose_estimator  : baca /overhead_camera/image_raw, deteksi ArUco
#                        id 0 (robot) & id 1 (target cube)
#                        -> /robot_pose_estimated, /target_pose
#   2) path_planner    : A* di atas citra overhead -> /planned_path, /danger
#   3) goal_controller : ikuti waypoint -> /cmd_vel
#                        (DIAM sampai dashboard mengirim /auto_enable = true)
# =============================================================

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([

        Node(
            package='robot_aku_vision',
            executable='pose_estimator',
            name='pose_estimator',
            output='screen',
        ),

        Node(
            package='robot_aku_vision',
            executable='path_planner',
            name='path_planner',
            output='screen',
        ),

        Node(
            package='robot_aku_control',
            executable='goal_controller',
            name='goal_controller',
            output='screen',
        ),
    ])
