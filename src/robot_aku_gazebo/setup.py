from setuptools import setup
import os
from glob import glob

package_name = 'robot_aku_gazebo'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*')),
        (os.path.join('share', package_name, 'worlds'),
            glob('worlds/*')),
        (os.path.join('share', package_name, 'config'),
            glob('config/*')),
        (os.path.join('share', package_name, 'models', 'target_cube'),
            [f for f in glob('models/target_cube/*') if os.path.isfile(f)]),
        (os.path.join('share', package_name, 'models', 'target_cube', 'materials', 'textures'),
            glob('models/target_cube/materials/textures/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Sara Devina Pardede',
    maintainer_email='saraparde2@users.noreply.github.com',
    description='Gazebo launch package',
    license='MIT',
    entry_points={
        'console_scripts': [
            'world_markers = robot_aku_gazebo.world_markers:main',
            'rviz_display = robot_aku_gazebo.rviz_display:main',
            'uts_rviz_display = robot_aku_gazebo.uts_rviz_display:main',
        ],
    },
)
