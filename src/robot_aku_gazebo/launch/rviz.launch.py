import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    pkg_gazebo = get_package_share_directory('robot_aku_gazebo')
    rviz_config = os.path.join(pkg_gazebo, 'config', 'arena.rviz')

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

        # marker robot + target (dari estimasi kamera atas)
        Node(
            package='robot_aku_gazebo',
            executable='rviz_display',
            name='rviz_display',
            output='screen',
        ),

        # RViz2 dengan konfigurasi arena
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config],
            output='screen',
        ),

    ])
