# Software architecture

One ROS 2 package, `robot_dock` (ament_python), built in `ns_ws` on the Raspberry Pi (Ubuntu 22.04, ROS 2 Humble).

## Nodes
| Node | File | Role |
|---|---|---|
| `motor_controller_node` | `codes/motor_controller.py` | `/cmd_vel` to per-wheel RPM, ramp, feed-forward + PI, PWM; reads the hall encoders on the GPIO pins and publishes `/odom` and TF `odom -> base_link` |
| `v_best` | `codes/v_best.py` (bottom of the file) | Detects the V in `/scan`; **never moves the robot**. Publishes `/dock/v_found`, `/dock/v_pose`, `/dock/v_info`, `/dock/markers` (RViz) |
| `v_nav` | `codes/v_nav.py` | Runs the docking state machine from `v_best.py` and publishes `/cmd_vel`, `/dock/status`, `/dock/docked`; writes a CSV log of every run to `~/dock_logs` |
| `encoder` / `odom` | `codes/encoder.py`, `codes/odom.py` | Separate encoder-to-`/wheel_states` and `/wheel_states`-to-`/odom` nodes for bench tests. Do **not** run them together with `motor_controller`: both claim the same GPIO pins |
| `sllidar_node` | external, `sllidar_ros2` | RPLidar A1 driver, `/scan` (settings in `config/lidar.yaml`) |
| `robot_state_publisher` | external | TF `base_link -> laser`, wheels, plate, port from `urdf/robot_dock.urdf` |
| `slam_toolbox` | external | Only in `map.launch.py` |

All tunable docking numbers are constants at the top of `v_best.py`; `config/dock_params.yaml` overrides them by name (a typo or a wrong type stops the node with a message).

## Docking state machine (`DockingController` in `v_best.py`)
```
IDLE -> ACQUIRE -> TURN_TO_STAGE -> DRIVE_TO_STAGE -> TURN_TO_DOCK -> (ACQUIRE again if it started far away)
                                                                  -> DOCK_RUN -> SEATED -> DONE
any state -> FAIL   (V not found, wrong-way watchdog, e-stop, stale /odom, timeout)
```
1. **ACQUIRE**: robot stands still, fuses 30 scans containing the V (median apex, mean axis).
2. **Stage**: turns towards the docking region on the dock axis, drives there on odometry, turns to face the dock. If it started farther than 1.0 m from the apex it measures the V again from the edge of the docking region.
3. **DOCK_RUN**: straight run along the axis to the stand-off (port 0.50 m from the apex) with heading hold.
4. **SEATED**: holds still, takes a final lidar look, and if it is outside the MiR-level tolerance makes one fine correction. Then prints the `DOCKED` banner with sideways, distance and angular error, and a lidar-versus-encoder cross-check.
5. With `final_push:=true` it pushes into the dock instead of stopping at the stand-off.

While driving on odometry every fresh scan that shows the V corrects the stored dock pose (live fusion, gated so a wrong detection is ignored).

## V detection (`detect_v`)
Corner method (two fitted lines meeting at an apex, angle and wing length checked) first; a piecewise-line detector as fallback; and a template fit when the robot's own plate hides part of the V (lidar plane level with the plate).

## Topics
| Topic | Type | Direction |
|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | in (v_best, v_nav, slam) |
| `/odom` | `nav_msgs/Odometry` | in (v_nav); must be continuous wheel odometry |
| `/cmd_vel` | `geometry_msgs/Twist` | out (v_nav) to motor_controller |
| `/dock/start` | `std_msgs/Bool` | in: True starts a run (auto start is on by default) |
| `/dock/estop` | `std_msgs/Bool` | in: True stops immediately and aborts |
| `/dock/step` | `std_msgs/Bool` | in: continue, only in step mode |
| `/dock/status`, `/dock/docked` | `String`, `Bool` (latched) | out |
| `/dock/v_found`, `/dock/v_pose`, `/dock/v_info`, `/dock/markers` | Bool, PoseStamped, String, MarkerArray | out (v_best) |

## Frames
`odom -> base_link` from `motor_controller`; `base_link` is the middle of the wheel axle. `base_link -> laser` and the rest from the URDF. The lidar pose in the URDF must equal `LIDAR_X/Y/YAW_IN_BASE`; `dock.launch.py` prints a warning if they differ.
