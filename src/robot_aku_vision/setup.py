from setuptools import find_packages, setup

package_name = 'robot_aku_vision'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Sara Devina Pardede',
    maintainer_email='saraparde2@users.noreply.github.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'camera_view = robot_aku_vision.camera_view:main',
            'aruco_detector = robot_aku_vision.aruco_detector:main',
            'pose_estimator = robot_aku_vision.pose_estimator:main',
            'path_planner = robot_aku_vision.path_planner:main',
            'led_snapshot = robot_aku_vision.led_snapshot:main',
        ],
    },
)
