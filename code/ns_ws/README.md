# ns_ws  -  package robot_dock

    src/robot_dock/robot_dock/codes/motor_controller.py   YOUR motor controller (motors, encoders, /odom, TF odom->base_link)
    src/robot_dock/robot_dock/codes/v_best.py             V detection (120 deg, wings 260 mm, opening 450 mm) + docking logic + node "v_best" (RViz markers)
    src/robot_dock/robot_dock/codes/v_nav.py              node "v_nav": runs the docking, publishes /cmd_vel
    src/robot_dock/launch/dock.launch.py                  lidar + URDF/TF + motor_controller + v_best + v_nav (run it alone, the robot docks)
    src/robot_dock/launch/map.launch.py                   lidar + URDF/TF + motor_controller + slam_toolbox
    src/robot_dock/config/dock_params.yaml                every docking / V-detection constant of v_best.py (overrides the defaults in the code)
    src/robot_dock/config/motor_controller.yaml           ROS parameters of motor_controller_node (wheelbase 0.342, PI gains, ramps, ppr)
    src/robot_dock/config/lidar.yaml                      sllidar_node parameters
    src/robot_dock/config/slam_toolbox.yaml               slam_toolbox settings for map.launch.py
    src/robot_dock/urdf/robot_dock.urdf                   chassis, wheels, front plate, female port, laser (fixed joints; base_link = wheel axle)
    src/robot_dock/rviz/dock.rviz                         RViz layout: RobotModel, TF, /scan, /dock/markers

## Parameters
Change a docking value in config/dock_params.yaml (key = constant name in v_best.py; a typo or wrong type stops the node with a message).
The lidar pose in the URDF (laser_joint) must equal LIDAR_X/Y/YAW_IN_BASE in dock_params.yaml; the launch file warns if not.
After editing a yaml/urdf without --symlink-install: rebuild. With --symlink-install a rebuild is only needed after the first time.

## Build and run (on the Pi)
    cd ~/ns_ws && colcon build --packages-select robot_dock --symlink-install && source install/setup.bash
    ros2 launch robot_dock dock.launch.py detect_only:=true     # 1. check the V only, the robot cannot move
    ros2 launch robot_dock dock.launch.py dry_run:=true         # 2. measure + print the plan, no motion
    ros2 launch robot_dock dock.launch.py                       # 3. dock: stops with the female port STANDOFF_PORT_TO_APEX from the apex
RViz (start it yourself): rviz2 -d $(ros2 pkg prefix robot_dock)/share/robot_dock/rviz/dock.rviz
Emergency stop: ros2 topic pub --once /dock/estop std_msgs/msg/Bool '{data: true}'

## Numbers to check on the real robot (all marked [MEASURE] in dock_params.yaml)
LIDAR_X_IN_BASE (+0.070 since the new top plate), LIDAR_YAW_IN_BASE, PLATE_GAP, PORT_BEHIND_PLATE_FRONT (0.12), CHASSIS_LENGTH, MIN_LINEAR_CMD (0.20), WHEELBASE (0.342, also in motor_controller.yaml).
Calibrate the wheelbase with a 360 deg turn (the cross-check in the final report shows if encoders and lidar disagree).
