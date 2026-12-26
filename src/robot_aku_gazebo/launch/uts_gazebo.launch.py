#!/usr/bin/env python3
# =============================================================
#  uts_gazebo.launch.py  -  Gazebo dengan ARENA UTS
#
#     ros2 launch robot_aku_gazebo uts_gazebo.launch.py
#
#  Sama seperti gazebo.launch.py, bedanya:
#   - world  : arena_uts.sdf (150 x 300 cm, celah bola 20 cm)
#   - robot  : robot_uts.urdf.xacro (robot kecil, lebar 10 cm, 2 LED)
#   - robot  : muncul di titik start (depan balok), menghadap atas
#   - target_cube ArUco tidak dipakai (tujuan diatur mission_manager)
# =============================================================
import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import xacro

# titik start robot (harus sama dengan uts_waypoints.py)
START_X = '-1.05'
START_Y = '0.522'
START_YAW = '0.0'


def generate_launch_description():
    pkg_desc = get_package_share_directory('robot_aku_description')
    pkg_gazebo = get_package_share_directory('robot_aku_gazebo')

    xacro_file = os.path.join(pkg_desc, 'urdf', 'robot_uts.urdf.xacro')
    marker_texture_path = os.path.join(
        pkg_desc, 'materials', 'textures', 'marker_0.png'
    )
    robot_description = xacro.process_file(
        xacro_file,
        mappings={'marker_texture_path': marker_texture_path}
    ).toxml()

    world = os.path.join(pkg_gazebo, 'worlds', 'arena_uts.sdf')

    return LaunchDescription([

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': True
            }],
        ),

        ExecuteProcess(
            cmd=['gz', 'sim', '-r', world],
            output='screen',
        ),

        Node(
            package='ros_gz_sim',
            executable='create',
            arguments=[
                '-string', robot_description,
                '-name', 'robot_aku',
                '-x', START_X,
                '-y', START_Y,
                '-z', '0.03',
                '-Y', START_YAW,
            ],
            output='screen',
        ),

        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=[
                '/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist',
                '/odom@nav_msgs/msg/Odometry@gz.msgs.Odometry',
                '/imu@sensor_msgs/msg/Imu@gz.msgs.IMU',
                '/camera/image_raw@sensor_msgs/msg/Image@gz.msgs.Image',
                '/overhead_camera/image_raw@sensor_msgs/msg/Image@gz.msgs.Image',
                '/clock@rosgraph_msgs/msg/Clock@gz.msgs.Clock',
                '/joint_states@sensor_msgs/msg/JointState@gz.msgs.Model',
                '/tf@tf2_msgs/msg/TFMessage@gz.msgs.Pose_V',
            ],
            output='screen',
        ),

    ])
