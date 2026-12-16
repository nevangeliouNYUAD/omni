import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'omni_bringup'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Include all launch files. This is the most important line here!
        (os.path.join('share', package_name), glob('launch/*.launch.py')),
        # Include all config files. This is the most important line here!
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools', 'os', 'glob'],
    zip_safe=True,
    maintainer='omninuc',
    maintainer_email='omninuc@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'pixhawk_highres_imu = omni_bringup.pixhawk_highres_imu_node:main',
            'omni_mocap_pose_init = omni_bringup.omni_mocap_pose_init:main',
        ],
    },
)