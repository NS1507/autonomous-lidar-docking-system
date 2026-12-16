# Autonomous Lidar Docking System

A differential-drive robot that finds a V-shaped dock marker with a 2D lidar, lines itself up with it and drives straight in to a set stand-off distance. Docking is a plug-and-socket charging dock: the robot's female port meets the dock's male plug, and a small STM32 circuit on the dock closes the charging relay only after contact is confirmed.

Built for the SYSTEM DESIGN project on real hardware (Raspberry Pi 4B, ROS 2 Humble, RPLidar A1M8).

![docking geometry](hardware/mechanical/docking_geometry.svg)

## What is in this repo
```
hardware/     BOM, circuit diagrams, wiring, dimensions   -> hardware/README.md
code/ns_ws/   the ROS 2 workspace: package robot_dock      -> code/ns_ws/README.md
docs/         software architecture and the real-robot result
```
Full tree:
```
├── code
│   └── ns_ws
│       ├── src
│       │   └── robot_dock
│       │       ├── config
│       │       │   ├── dock_params.yaml
│       │       │   ├── lidar.yaml
│       │       │   ├── motor_controller.yaml
│       │       │   └── slam_toolbox.yaml
│       │       ├── launch
│       │       │   ├── dock.launch.py
│       │       │   └── map.launch.py
│       │       ├── resource
│       │       │   └── robot_dock
│       │       ├── robot_dock
│       │       │   ├── codes
│       │       │   │   ├── __init__.py
│       │       │   │   ├── encoder.py
│       │       │   │   ├── motor_controller.py
│       │       │   │   ├── odom.py
│       │       │   │   ├── v_best.py
│       │       │   │   └── v_nav.py
│       │       │   └── __init__.py
│       │       ├── rviz
│       │       │   └── dock.rviz
│       │       ├── urdf
│       │       │   └── robot_dock.urdf
│       │       ├── package.xml
│       │       ├── setup.cfg
│       │       └── setup.py
│       └── README.md
├── docs
│   ├── architecture.md
│   └── results.md
├── hardware
│   ├── circuits
│   │   ├── dock_circuit.svg
│   │   └── robot_wiring.svg
│   ├── mechanical
│   │   ├── dimensions.md
│   │   └── docking_geometry.svg
│   ├── BOM.md
│   ├── README.md
│   └── bom.csv
├── .gitignore
├── LICENSE
└── README.md
```

## Quick start (on the Pi)
```bash
sudo apt install ros-humble-slam-toolbox ros-humble-robot-state-publisher   # plus sllidar_ros2 (RPLidar driver) in your workspace
cd code/ns_ws
colcon build --packages-select robot_dock --symlink-install && source install/setup.bash

ros2 launch robot_dock dock.launch.py detect_only:=true   # 1. lidar + V detection only, the robot cannot move
ros2 launch robot_dock dock.launch.py dry_run:=true       # 2. measure the V, print the plan, no motion
ros2 launch robot_dock dock.launch.py                     # 3. dock: stops with the female port 0.50 m from the apex
ros2 launch robot_dock dock.launch.py final_push:=true    # 4. after aligning, push into the dock
ros2 launch robot_dock map.launch.py                      # build a map (lidar + URDF + motor_controller + slam_toolbox)
```
RViz is started by hand: `rviz2 -d $(ros2 pkg prefix robot_dock)/share/robot_dock/rviz/dock.rviz`

**Emergency stop:** `ros2 topic pub --once /dock/estop std_msgs/msg/Bool '{data: true}'`

Before the first run on a robot, check every `[MEASURE]` value in `config/dock_params.yaml` (lidar position, plate gap, port position, `MIN_LINEAR_CMD`, wheelbase) against a tape measure, and calibrate the wheelbase with a 360 deg turn.

## How it works (short)
The robot stands still and fuses 30 lidar scans into one measurement of the V (apex and axis). From then on it moves on wheel odometry to a point on the dock axis, turns to face the dock and runs straight in; fresh scans keep correcting the stored dock pose while it moves. It finishes with a final lidar check and prints the sideways, distance and angular error against MiR-level tolerances. Safety stops: V not found, driving the wrong way, stale `/odom`, e-stop, time limits. Details in [`docs/architecture.md`](docs/architecture.md).

## Result so far
One recorded real run (25 Nov 2026): started 2.52 m from the V and 309 mm off axis; the final lidar check read +5 mm sideways and -3.1 deg. See [`docs/results.md`](docs/results.md) for the numbers and what is not yet verified.

## Hardware
See [`hardware/README.md`](hardware/README.md): [BOM](hardware/BOM.md), [dock circuit](hardware/circuits/dock_circuit.svg), [robot wiring](hardware/circuits/robot_wiring.svg).

## Known gaps
- The dock microcontroller sketch (Arduino, STM32 core 3.1.0) is not in the repo yet; add it under `firmware/dock_mcu/`.
- `v_nav.py`'s docstring still mentions `v_check.launch.py` and `step_mode:=true` as launch options; the launch file only exposes `detect_only`, `dry_run`, `final_push` and `serial_port` (use `detect_only:=true` for the live V reading).
- No simulation is included.

## Licence
MIT, see [`LICENSE`](LICENSE).
