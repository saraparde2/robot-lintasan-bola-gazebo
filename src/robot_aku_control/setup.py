from setuptools import setup

package_name = 'robot_aku_control'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Sara Devina Pardede',
    maintainer_email='saraparde2@users.noreply.github.com',
    description='Motion control package',
    license='MIT',
    entry_points={
        'console_scripts': [
            'teleop_node = robot_aku_control.teleop_node:main',
            'goal_controller = robot_aku_control.goal_controller:main',
            'mission_manager = robot_aku_control.mission_manager:main',
            'led_controller = robot_aku_control.led_controller:main',
        ],
    },
)
