from glob import glob
from setuptools import find_packages, setup

package_name = 'robot_dock'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/urdf', glob('urdf/*.urdf')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools', 'numpy', 'pyyaml'],
    zip_safe=True,
    maintainer='crobot',
    maintainer_email='crobot@todo.todo',
    description='Encoders, odometry, motor controller, V detection and docking navigation',
    license="MIT",
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'motor_controller = robot_dock.codes.motor_controller:main',
            'v_best = robot_dock.codes.v_best:main',
            'v_nav = robot_dock.codes.v_nav:main',
            'encoder = robot_dock.codes.encoder:main',
            'odom = robot_dock.codes.odom:main',
        ],
    },
)
