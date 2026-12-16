#!/usr/bin/env python3
"""
map.launch.py : build a map.  RPLidar A1 + URDF/TF + motor_controller (odometry) + slam_toolbox (settings in config/*.yaml).

    ros2 launch robot_dock map.launch.py

Drive the robot slowly around (teleop or your own controller). RViz: Fixed Frame "map", add Map (/map) and LaserScan (/scan).
Save the map:   mkdir -p ~/maps && ros2 run nav2_map_server map_saver_cli -f ~/maps/lab     (sudo apt install ros-humble-nav2-map-server)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SHARE = get_package_share_directory("robot_dock")
CFG = lambda name: os.path.join(SHARE, "config", name)
URDF = os.path.join(SHARE, "urdf", "robot_dock.urdf")

def generate_launch_description():
    with open(URDF) as f:
        urdf = f.read()
    lidar = Node(package="sllidar_ros2", executable="sllidar_node", name="sllidar_node", output="screen",
                 parameters=[CFG("lidar.yaml"), {"serial_port": LaunchConfiguration("serial_port")}])
    # base_link -> laser (and the rest of the robot) from urdf/robot_dock.urdf
    rsp = Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
               parameters=[{"robot_description": urdf}])
    # your motor controller gives /odom + TF odom -> base_link and listens to /cmd_vel (drive it with teleop_twist_keyboard)
    motor = Node(package="robot_dock", executable="motor_controller", output="screen", parameters=[CFG("motor_controller.yaml")])
    slam = Node(package="slam_toolbox", executable="async_slam_toolbox_node", name="slam_toolbox", output="screen",
                parameters=[CFG("slam_toolbox.yaml")])
    return LaunchDescription([DeclareLaunchArgument("serial_port", default_value="/dev/ttyUSB0"), lidar, rsp, motor, slam])
