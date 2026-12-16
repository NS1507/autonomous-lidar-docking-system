# Dimensions

All robot distances are measured from the wheel axle (`base_link` origin), x forward, y left. They are the defaults in
[`code/ns_ws/src/robot_dock/config/dock_params.yaml`](../../code/ns_ws/src/robot_dock/config/dock_params.yaml) and the URDF; the numbers marked [MEASURE] there must be checked on the real robot.

## Robot
| Item | Value | Config key |
|---|---|---|
| Chassis | 415 x 310 mm, axle at mid-length | `CHASSIS_LENGTH` 0.415 |
| Wheels | 100 mm diameter, 32 mm wide, centre to centre 0.342 m | `WHEELBASE` 0.342, `wheel_radius` 0.05 |
| Mass | 13 kg fully loaded | URDF |
| Lidar (RPLidar A1M8) | 0.070 m in front of the axle, 0 deg ray points forward | `LIDAR_X_IN_BASE`, `LIDAR_YAW_IN_BASE` |
| Front plate | 202 mm wide, 2 mm thick, rear face 0.10 m in front of the chassis | `PLATE_WIDTH`, `PLATE_THICKNESS`, `PLATE_GAP` |
| Plate front face | 0.3095 m ahead of the axle (derived) | `PLATE_FRONT_X_IN_BASE` |
| Female port | 0.12 m behind the plate front face = 0.1895 m ahead of the axle | `PORT_BEHIND_PLATE_FRONT`, `PORT_X_IN_BASE` |

## Dock
| Item | Value | Config key |
|---|---|---|
| V marker | 120 deg included angle | `V_INCLUDED_ANGLE_DEG` |
| Wings | 260 mm each | `V_WING_LENGTH` |
| Opening | 450 mm (derived: 2 x 0.26 x sin 60) | `V_OPENING` |
| Plates | 250 mm tall | - |
| Body | about 350 x 500 x 500 mm, 3D printed | - |
| Guide rails | flared, about 20 cm, 17 deg; capture about +/-7 cm at the mouth | `LATERAL_TOL_ACCEPT` |

## Where the robot stops
| Quantity | Value | Config key |
|---|---|---|
| Female port to V apex | 0.50 m | `STANDOFF_PORT_TO_APEX` |
| Lidar to V apex (derived) | 0.6195 m | `STANDOFF_LIDAR_TO_APEX` |
| Tolerances (MiR250 data sheet, as noted in the code) | +/-9 mm along the axis, +/-17 mm sideways, +/-3 deg | `MIR_X_TOL`, `MIR_Y_TOL`, `MIR_YAW_TOL_DEG` |

![geometry](docking_geometry.svg)
