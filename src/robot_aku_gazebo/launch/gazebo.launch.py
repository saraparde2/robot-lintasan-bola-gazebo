import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess, SetEnvironmentVariable
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import xacro


def generate_launch_description():
    pkg_desc = get_package_share_directory('robot_aku_description')
    pkg_gazebo = get_package_share_directory('robot_aku_gazebo')

    xacro_file = os.path.join(pkg_desc, 'urdf', 'robot.urdf.xacro')
    marker_texture_path = os.path.join(
        pkg_desc, 'materials', 'textures', 'marker_0.png'
    )
    robot_description = xacro.process_file(
        xacro_file,
        mappings={'marker_texture_path': marker_texture_path}
    ).toxml()

    target_cube_xacro = os.path.join(
        pkg_gazebo, 'models', 'target_cube', 'target_cube.urdf.xacro'
    )
    target_cube_texture_path = os.path.join(
        pkg_gazebo, 'models', 'target_cube', 'materials', 'textures', 'marker_1.png'
    )
    target_cube_description = xacro.process_file(
        target_cube_xacro,
        mappings={'marker_texture_path': target_cube_texture_path}
    ).toxml()

    world = os.path.join(pkg_gazebo, 'worlds', 'my_world.sdf')

    existing_resource_path = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    models_path = os.path.join(pkg_gazebo, 'models')
    new_resource_path = models_path
    if existing_resource_path:
        new_resource_path = models_path + os.pathsep + existing_resource_path

    return LaunchDescription([

        SetEnvironmentVariable(
            name='GZ_SIM_RESOURCE_PATH',
            value=new_resource_path
        ),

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
                '-z', '0.1'
            ],
            output='screen',
        ),

        Node(
            package='ros_gz_sim',
            executable='create',
            arguments=[
                '-string', target_cube_description,
                '-name', 'target_cube',
                '-x', '-1.5',
                '-y', '2.3',
                '-z', '0.01',
            ],
            output='screen',
        ),

        Node(
            package='robot_aku_gazebo',
            executable='world_markers',
            name='world_markers',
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
