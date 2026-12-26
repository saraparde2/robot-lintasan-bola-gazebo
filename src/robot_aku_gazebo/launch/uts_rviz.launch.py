#!/usr/bin/env python3
# =============================================================
#  uts_rviz.launch.py  -  RViz untuk ARENA UTS
#
#  Jalankan di terminal ke-3, setelah uts_gazebo dan uts_nav:
#     ros2 launch robot_aku_gazebo uts_rviz.launch.py
#
#  Menampilkan arena (dinding, bola, balok), robot, jejak lintasan,
#  13 titik misi, status misi, dan jalur A* (/planned_path).
# =============================================================
import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    pkg_gazebo = get_package_share_directory('robot_aku_gazebo')
    rviz_config = os.path.join(pkg_gazebo, 'config', 'arena_uts.rviz')

    return LaunchDescription([

        # daftarkan frame 'map' di TF supaya RViz tidak error
        # "Fixed Frame [map] does not exist"
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='map_frame_publisher',
            arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom'],
            output='screen',
        ),

        Node(
            package='robot_aku_gazebo',
            executable='uts_rviz_display',
            name='uts_rviz_display',
            output='screen',
        ),

        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config],
            output='screen',
        ),

    ])
