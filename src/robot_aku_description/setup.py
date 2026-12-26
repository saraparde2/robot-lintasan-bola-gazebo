from setuptools import setup
import os
from glob import glob

package_name = 'robot_aku_description'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
    ('share/ament_index/resource_index/packages',
        ['resource/' + package_name]),
    ('share/' + package_name, ['package.xml']),
    (os.path.join('share', package_name, 'launch'),
        glob('launch/*.py')),

   (os.path.join('share', package_name, 'config'),
        glob('config/*')),

    # Daftarkan folder urdf
    (os.path.join('share', package_name, 'urdf'),
        glob('urdf/*')),

    # Daftarkan folder texture marker
    (os.path.join('share', package_name, 'materials', 'textures'),
        glob('materials/textures/*')),

],

    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Sara Devina Pardede',
    maintainer_email='saraparde2@users.noreply.github.com',
    description='Robot description package',
    license='MIT',
    entry_points={
        'console_scripts': [],
    },
)
