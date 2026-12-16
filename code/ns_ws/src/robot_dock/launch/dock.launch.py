#!/usr/bin/env python3
"""
dock.launch.py : lidar + motor controller + V detection + docking.  Run it alone, the robot docks by itself.

    ros2 launch robot_dock dock.launch.py                    # find the V, align, stop with the female port 0.50 m from the apex
    ros2 launch robot_dock dock.launch.py detect_only:=true  # lidar + V detection only, the robot cannot move
    ros2 launch robot_dock dock.launch.py dry_run:=true      # measure the V and print the plan, no motion
    ros2 launch robot_dock dock.launch.py final_push:=true   # after aligning, push into the dock (set SEATED_LIDAR_TO_APEX first)
Other:  serial_port:=/dev/ttyUSB1      Emergency stop: ros2 topic pub --once /dock/estop std_msgs/msg/Bool '{data: true}'
RViz (start it yourself):  rviz2 -d $(ros2 pkg prefix robot_dock)/share/robot_dock/rviz/dock.rviz
All distances, tolerances and speeds: config/dock_params.yaml (defaults are at the top of robot_dock/codes/v_best.py).
Other files: config/motor_controller.yaml, config/lidar.yaml, config/slam_toolbox.yaml, urdf/robot_dock.urdf, rviz/dock.rviz.
"""
import os
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument as Arg
from launch.conditions import UnlessCondition
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue as PV

from robot_dock.codes import v_best as dc

SHARE = get_package_share_directory("robot_dock")
CFG = lambda name: os.path.join(SHARE, "config", name)
URDF = os.path.join(SHARE, "urdf", "robot_dock.urdf")


def check_urdf():
    """Warn when the lidar pose in the URDF differs from LIDAR_*_IN_BASE (the number the docking maths uses)."""
    for j in ET.parse(URDF).getroot().findall("joint"):
        if j.get("name") == "laser_joint":
            o = j.find("origin")
            x, y, _ = (float(v) for v in o.get("xyz").split())
            yaw = float(o.get("rpy").split()[2])
            if abs(x - dc.LIDAR_X_IN_BASE) > 1e-6 or abs(y - dc.LIDAR_Y_IN_BASE) > 1e-6 or abs(yaw - dc.LIDAR_YAW_IN_BASE) > 1e-6:
                print("[dock.launch] WARNING: the lidar pose in urdf/robot_dock.urdf (x %.3f y %.3f yaw %.3f) differs from v_best.py "
                      "(x %.3f y %.3f yaw %.3f): the URDF is what TF uses, the docking maths uses v_best.py. Make them equal."
                      % (x, y, yaw, dc.LIDAR_X_IN_BASE, dc.LIDAR_Y_IN_BASE, dc.LIDAR_YAW_IN_BASE))


def generate_launch_description():
    dc.load_config(CFG("dock_params.yaml"))              # the launch file itself uses LIDAR_* / WHEELBASE: same numbers as the nodes
    check_urdf()
    flag = lambda n: PV(LC(n), value_type=bool)
    moving = UnlessCondition(LC("detect_only"))
    with open(URDF) as f:
        urdf = f.read()
    return LaunchDescription([
        Arg("serial_port", default_value="/dev/ttyUSB0"), Arg("detect_only", default_value="false"),
        Arg("dry_run", default_value="false"), Arg("final_push", default_value="false"),
        # RPLidar A1 -> /scan  (config/lidar.yaml; the serial_port argument wins)
        Node(package="sllidar_ros2", executable="sllidar_node", name="sllidar_node", output="screen",
             parameters=[CFG("lidar.yaml"), {"serial_port": LC("serial_port")}]),
        # the robot's TF tree from the URDF: base_link -> laser, chassis, wheels, front_plate, female_port
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
             parameters=[{"robot_description": urdf}]),
        # your motor controller: /cmd_vel -> motors, encoders -> /odom + TF odom -> base_link   (config/motor_controller.yaml)
        Node(package="robot_dock", executable="motor_controller", output="screen", condition=moving,
             parameters=[CFG("motor_controller.yaml")]),
        Node(package="robot_dock", executable="v_best", output="screen",                       # V detection -> /dock/markers
             parameters=[{"config_file": CFG("dock_params.yaml")}]),
        Node(package="robot_dock", executable="v_nav", output="screen", condition=moving,      # docking -> /cmd_vel
             parameters=[{"config_file": CFG("dock_params.yaml"), "dry_run": flag("dry_run"), "final_push": flag("final_push")}]),
    ])
