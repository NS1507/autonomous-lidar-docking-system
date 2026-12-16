#!/usr/bin/env python3
"""
v_best.py  --  V DETECTION (the brain) + the v_best node that shows the V.   The robot never moves because of THIS node.
=================================================================================

WHAT THIS FILE DOES
-------------------
1.  Finds the V-shaped marker of the dock in a 2-D lidar scan
    (two straight wings that meet at an apex with a known included angle).
2.  Turns that V into a "dock pose": where the apex is and which way the dock
    axis points, expressed in the robot's own frame.
3.  Holds the docking state machine (class DockingController) that v_nav.py runs:
        ACQUIRE -> (TURN_TO_STAGE -> DRIVE_TO_STAGE -> TURN_TO_DOCK -> ACQUIRE)*
                -> FINAL_APPROACH -> SEATED -> DONE            (or FAIL)
    and returns a (linear, angular) velocity command every control tick.
4.  At the very bottom: the ROS node "v_best" (detection only, never publishes /cmd_vel):
        subscribes   /scan              sensor_msgs/LaserScan
                     /dock/status       std_msgs/String           (optional, shown in the RViz text while v_nav runs)
        publishes    /dock/v_found      std_msgs/Bool             True while a V is detected
                     /dock/v_pose       geometry_msgs/PoseStamped apex position, x axis = dock axis, in the robot frame
                     /dock/v_info       std_msgs/String           the numbers of the terminal line
                     /dock/markers      visualization_msgs/MarkerArray  wings (yellow), apex (red), axis (blue), stop point (green), text
    Terminal line, once per second, for example:
        V FOUND  lidar->apex along axis 0.742 m | lateral +0.013 m | heading +1.2 deg | V angle 119.6 deg | wings 0.26/0.25 m | rms 6 mm | corner
    "along axis" is the number you need for SEATED_LIDAR_TO_APEX: push the robot by hand until the plug is fully mated and read it.

    Run it alone:   ros2 launch robot_dock dock.launch.py detect_only:=true     (lidar + V detection, the robot cannot move)

The same file is imported by v_nav.py, so what you check here is exactly what the docking run uses.

DOCK USED HERE: V of 120 deg, wings 260 mm, opening 450 mm (change V_* below for another dock)

HOW THE REAL HARDWARE HELPS
---------------------------
The robot has a front plate with the female socket and two bearings at its lower
corners.  The dock has two flared guide rails.  The lidar therefore only has to
bring the robot onto the dock axis with a few mm / a few degrees of error, drive
it straight in, and the rails + bearings + floating plug (springs, linear
bearings) absorb the remainder.  That is why the last stretch is odometry-only.

EVERY NUMBER YOU MAY WANT TO TUNE IS IN THE PARAMETER BLOCK BELOW.
Parameters marked  [MEASURE]  must be checked on your real robot / dock.
"""

import math
import numpy as np

# =============================================================================
#  PARAMETERS  (all control and geometry parameters live here, above the code)
# =============================================================================

# ---- A. ROS topic names (used by v_nav.py) ---------------------------
SCAN_TOPIC      = "/scan"          # sensor_msgs/LaserScan from the RPLidar
ODOM_TOPIC      = "/odom"          # nav_msgs/Odometry (must be CONTINUOUS: wheel/EKF odom, NOT amcl pose)
CMD_VEL_TOPIC   = "/cmd_vel"       # geometry_msgs/Twist -> your motor controller
START_TOPIC     = "/dock/start"    # std_msgs/Bool : publish True to start docking
STATUS_TOPIC    = "/dock/status"   # std_msgs/String : human readable state
DOCKED_TOPIC    = "/dock/docked"   # std_msgs/Bool : True when seated on the dock
CONTACT_TOPIC   = ""               # optional std_msgs/Bool from the dock MCU ("" = not used)
CONTROL_RATE_HZ = 20.0             # control loop frequency
AUTO_START      = True             # True = docking starts by itself (v_nav waits start_delay_s after /scan and /odom arrive)

# ---- B. Robot geometry (metres) ---------------------------------------------
WHEELBASE         = 0.342          # wheel centre to wheel centre
LIDAR_X_IN_BASE   = 0.070          # [MEASURE] lidar is 70 mm IN FRONT of the wheel axle (negative = behind)
LIDAR_Y_IN_BASE   = 0.0            # [MEASURE] lateral lidar offset (left positive)
LIDAR_YAW_IN_BASE = 0.0            # [MEASURE] rad. Angle of the lidar's 0-degree ray relative to robot front (0 = lidar now faces forward).
                                   #           Put an object in front of the robot and print the beam angle that sees it.
CHASSIS_LENGTH    = 0.415          # chassis length; its front edge is CHASSIS_LENGTH/2 ahead of the axle
PLATE_GAP         = 0.10           # [MEASURE] chassis front edge -> the plate's attached (rear) face: 10 cm
PLATE_THICKNESS   = 0.002          # [MEASURE] plate thickness: 2 mm
PLATE_WIDTH       = 0.202          # plate width
PLATE_FRONT_X_IN_BASE = CHASSIS_LENGTH / 2.0 + PLATE_GAP + PLATE_THICKNESS   # = 0.3095 m: plate FRONT face ahead of the axle
PORT_BEHIND_PLATE_FRONT = 0.12     # [MEASURE] the female port sits this far BEHIND the front face of the plate (towards the robot). If your port is
                                   # IN FRONT of the plate instead, make this negative (-0.12).
PORT_X_IN_BASE    = PLATE_FRONT_X_IN_BASE - PORT_BEHIND_PLATE_FRONT   # = 0.1895 m: the female port ahead of the axle
SELF_FILTER_ENABLED = True         # drop lidar returns that come from the robot's own plate
SELF_FILTER_MARGIN  = 0.03         # m  grow the plate box by this much before dropping points

# ---- C. Dock geometry (metres / degrees) ------------------------------------
V_INCLUDED_ANGLE_DEG = 120.0       # [MEASURE] angle between the two wings of the V (your dock: 120 deg)
V_ANGLE_TOL_DEG      = 20.0        # accept V if measured angle is within this of the above (your 90-deg check used +-20)
V_WING_LENGTH        = 0.26        # [MEASURE] physical wing length: 260 mm
V_OPENING            = 2.0 * V_WING_LENGTH * math.sin(math.radians(V_INCLUDED_ANGLE_DEG / 2.0))   # = 0.450 m, the opening you measured
V_WING_MIN_VISIBLE   = 0.12        # a wing must show at least this much length in the scan
V_WING_MAX_VISIBLE   = 0.34        # ...and not more than this (rejects long walls)
V_MIN_RANGE          = 0.05        # ignore returns closer than this
V_MAX_RANGE          = 12.0        # no distance limit: uses everything the lidar returns (A1 max about 12 m)
V_FOV_DEG            = 360.0       # look all around (360 = no field-of-view limit, like your standalone v_best)
CLUSTER_GAP          = 0.07        # a jump bigger than this between neighbouring beams starts a new object (0.07 bridges 1-2 missing beams)
MIN_CLUSTER_POINTS   = 14          # smallest object that may be a V
LINE_RMS_MAX         = 0.020       # max point-to-line RMS error of each fitted wing (m)
CORNER_TRIM_POINTS   = 2           # points dropped on each side of the corner before line fitting

# ---- C2. When the plate hides part of the V (lidar plane NOT above the plate top) --------------------
PLATE_OCCLUSION_MODE = "auto"      # "auto": decide per scan (lidar sees its own plate -> occluded); "on" / "off" to force
PLATE_HIT_THRESHOLD  = 8           # beams on the own plate that mean "the plate is in the lidar plane"
SHADOW_MARGIN        = 0.01        # m  grow the plate's shadow by this much when judging what the lidar can see
TPL_X_RANGE          = (0.20, 12.0)    # m  search window for the apex, robot frame (x forward)
TPL_Y_RANGE          = (-0.50, 0.50)   # m  search window for the apex, robot frame (y left)
TPL_GRID_STEP        = 0.03        # m  coarse search step
TPL_ANGLE_RANGE_DEG  = 45.0        # deg the dock may be rotated this much from "facing me"
TPL_ANGLE_STEP_DEG   = 4.0         # deg coarse search step
TPL_INLIER_DIST      = 0.015       # m  a point supports the template if it is this close to a wing
TPL_MIN_WING_INLIERS = 8           # each wing needs at least this many supporting points. STRICT on purpose: with 4-6 points
                                   # (what a plate-hidden V shows at 0.7 m) about 40 % of the fits are WRONG; with 8 none were
TPL_CANDIDATES       = 6           # how many distinct coarse candidates are refined and checked
TPL_MIN_COVERAGE     = 0.70        # share of the template wing that the lidar could see and that has a point
TPL_FALLBACK_WHEN_CLEAR = False    # False: when the plate is NOT in the way only the fast corner method runs (about 1 ms). True would also run
                                   # the template search when the corner method fails: ~0.1 s on a PC, about 1 s on a Raspberry Pi, on EVERY
                                   # scan that shows other objects but no V - that stalls the nodes

# ---- D. Where the robot must stop ------------------------------------------
STANDOFF_ONLY        = True        # True: align with the V, drive to the standoff and STOP there (no final push, nothing touches
                                   # the dock). False: after aligning, push straight into the dock. v_nav sets this from its
                                   # launch argument final_push (final_push:=true -> STANDOFF_ONLY False).
STANDOFF_PORT_TO_APEX = 0.50       # [YOUR REQUIREMENT] stop with the FEMALE PORT this far from the V apex (along the dock axis)
STANDOFF_LIDAR_TO_APEX = STANDOFF_PORT_TO_APEX + (PORT_X_IN_BASE - LIDAR_X_IN_BASE)   # = 0.50 + 0.1195 = 0.6195 m: the same stop
                                   # expressed as lidar-to-apex (the lidar is what measures it)
STANDOFF_RANGE_TOL   = 0.009       # m   accepted error of that distance = MiR X tolerance (MIR_X_TOL)
STANDOFF_RANGE_TOL_ACCEPT = 0.05   # m   accepted when the error is too small to correct with the motor dead-band
STAGE_LIDAR_TO_APEX  = 0.90        # pre-dock "staging" distance [push mode only]
RAIL_MOUTH_LIDAR_TO_APEX = 0.69    # [MEASURE] lidar-to-apex when the plate bearings are just at the MOUTH of the guide rails.
                                   #           The staging point must NOT be closer than this (bearings would already be
                                   #           between the rails and turning in place would swing them into the rail walls).
STAGE_OCCLUDED       = 0.90        # staging distance when the plate hides part of the V (keep >= RAIL_MOUTH_LIDAR_TO_APEX)
OCCLUDED_RECHECK_MARGIN = 0.05     # if the V was measured from farther than STAGE_OCCLUDED + this, move closer and re-measure
SEATED_LIDAR_TO_APEX = 0.50        # [MEASURE] lidar-to-apex distance when plug and socket are fully mated
OVERDRIVE            = 0.015       # push this much past "seated" to compress the floating-plug springs
MAX_FINAL_TRAVEL     = 0.60        # safety: refuse a final approach longer than this

# ---- E. Motion limits and motor dead-band -----------------------------------
MAX_LINEAR           = 0.20        # m/s  hard cap on any command (= the motor dead-band floor: the slowest this robot moves reliably)
MAX_ANGULAR          = 1.20        # rad/s hard cap on any command (1.17 = slowest turn the dead-band allows)
MIN_LINEAR_CMD       = 0.20        # [MEASURE] smallest m/s that really moves the robot (your DC motors: ~0.2)
MIN_ANGULAR_CMD      = 2.0 * MIN_LINEAR_CMD / WHEELBASE   # rad/s. Same dead-band seen as wheel speed (=1.17 at 0.2)
FINAL_APPROACH_SPEED = 0.20        # m/s during the last straight push (never below MIN_LINEAR_CMD)

# ---- F. Tolerances ------------------------------------------------------------
# MiR level: the MiR250 data sheet gives, for docking to a V-marker, +-9 mm on X, +-17 mm on Y and +-3 deg yaw. The run is judged
# against these (printed in the DOCKED banner); outside them the robot makes ONE fine correction (FINE_TRIM_ATTEMPTS).
MIR_X_TOL            = 0.009       # m   along the dock axis (stand-off distance)
MIR_Y_TOL            = 0.017       # m   sideways
MIR_YAW_TOL_DEG      = 3.0         # deg heading
FINE_TRIM_ATTEMPTS   = 1           # after stopping: if the lidar check is outside the MiR tolerance, measure again and correct this many times
LATERAL_TOL_FINAL    = 0.017       # m   max sideways offset of the lidar from the dock axis = MiR Y tolerance (MIR_Y_TOL)
HEADING_TOL_FINAL    = 3.0         # deg max heading error = MiR yaw tolerance (MIR_YAW_TOL_DEG)
LATERAL_TOL_ACCEPT   = 0.030       # m   "good enough for the rails": the flared rails capture +/-7 cm at the mouth, so push
HEADING_TOL_ACCEPT   = 5.0         # deg ...anyway inside these when the error is too small to correct with these motors,
                                   #     or when the alignment attempts are used up
ROT_TOL_DEG          = 2.0         # deg a rotation is "done" when error is below this
POSITION_TOL         = 0.03        # m   a drive-to-point is "done" inside this distance
REALIGN_MIN_DIST     = 0.03        # m   if the staging point is closer than this, skip the drive
MAX_ALIGN_ITERATIONS = 5           # re-measure / re-align attempts before giving up

# ---- F2. Lidar-versus-encoder cross-check (printed in the final report) ----------------------------------
CROSSCHECK_TOL_M     = 0.030       # m   lidar and encoder disagree about the dock position by more than this -> WARNING
CROSSCHECK_MOVE_FRAC = 0.08        # ...or the distance moved differs between encoders and lidar by more than this share (and CROSSCHECK_TOL_M)
CROSSCHECK_TOL_DEG   = 4.0         # deg ...or about the dock direction by more than this -> WARNING (one lidar V axis is good to ~1-2 deg)

# ---- G. Rotation controller (pulse-and-settle, needed because of the motor dead-band) ----
ROT_COARSE_DEG       = 20.0        # above this error rotate continuously, below it use short pulses
ROT_KP               = 2.0         # P gain used while rotating continuously (rad/s per rad)
ROT_PULSE_FRACTION   = 0.6         # a pulse covers only this fraction of the error (avoids overshoot)
ROT_PULSE_MIN_S      = 0.05        # shortest pulse (one control tick)
ROT_PULSE_MAX_S      = 0.30        # longest pulse
ROT_SETTLE_S         = 0.35        # wait after each pulse so the robot stops before re-measuring yaw

# ---- H. Straight-line driving -------------------------------------------------
DRIVE_KP_DIST        = 1.2         # P gain on distance while driving to the staging point
DRIVE_MAX_SPEED      = 0.20        # m/s while driving to the staging point
DRIVE_HEADING_KP     = 1.5         # steering gain while driving to the staging point
DRIVE_HEADING_DEADBAND_DEG = 4.0   # do not steer for errors smaller than this (dead-band would only jerk)
DRIVE_MAX_STEER      = 0.50        # rad/s steering cap while driving
BRAKE_LEAD_ALIGN     = 0.02        # stop commanding this early (m): the robot coasts about this far
BRAKE_LEAD_FINAL     = 0.015       # same, for the final push

FINAL_HEADING_HOLD     = True      # keep the robot parallel to the dock axis during the final push
FINAL_HEADING_KP       = 1.0       # rad/s per rad
FINAL_HEADING_DEADBAND_DEG = 2.5   # "strictly linear": only steer if the heading drifts more than this
FINAL_MAX_STEER        = 0.40      # rad/s steering cap during the final push
FINAL_MAX_LATERAL_DRIFT = 0.05     # m   abort the push if the robot drifts sideways more than this
FINAL_TIMEOUT_FACTOR   = 3.0       # abort if the push takes longer than factor * (distance / speed) + 2 s

# ---- I. Measuring the V (robot must be standing still) ------------------------
SCAN_ONCE_THEN_ODOM   = True       # True: stand still, take ACQUIRE_FRAMES scans ONCE, fix the V in the odom frame, then drive there with
                                   # odometry only (no re-measuring on the way). The lidar is only used for the final check in the report.
START_MAX_LIDAR_TO_APEX = 1.00     # m   the robot must start within this lidar-to-apex distance of the V (checked on the first measurement)
FAR_APPROACH          = True       # farther than START_MAX_LIDAR_TO_APEX: first drive to the docking region, measure the V again from there, then dock
FAR_MAX_LIDAR_TO_APEX = 6.00       # m   beyond this the robot refuses (the V axis is too uncertain / probably the wrong object)
START_MIN_MARGIN      = 0.05       # m   ...and not closer than the stand-off point minus this (the robot cannot reverse)
ALIGN_REGION_NOTE     = "docking region = on the dock axis, facing the V, between the stand-off point and START_MAX_LIDAR_TO_APEX"
WRONG_WAY_DEG         = 15.0       # watchdog: while turning, an error that grows by this much beyond its best value = wrong rotation direction
WRONG_WAY_M           = 0.08       # watchdog: while driving, a distance that grows by this much beyond its best value = driving away
LIVE_FUSION           = True       # while driving on odometry, every fresh scan that shows the V corrects the stored dock pose (see _fuse_live)
FUSE_GAIN_STILL       = 0.50       # share of the lidar-vs-odometry difference that is applied when the robot is (almost) still
FUSE_GAIN_MOVING      = 0.15       # ...while driving straight (scan and odom are not perfectly in step, so trust the lidar less)
FUSE_MAX_ANGULAR      = 0.15       # rad/s  no fusing while the robot turns faster than this (scan would be smeared)
FUSE_GATE_M           = 0.06       # m   a lidar V further than this from the odom prediction is treated as a wrong detection and ignored
FUSE_FAIL_M           = 0.25       # m   a disagreement this big (a 12 % wheel-scale error gives about 0.15 m) is not drift, it is a wrong frame
FUSE_FAIL_DEG         = 25.0       # deg ...same for the dock direction
FUSE_MAX_REJECTS      = 8          # this many scans IN A ROW that disagree with odometry: stop (lidar mount yaw / motor direction wrong)
FUSE_GATE_DEG         = 8.0        # deg ...same for the dock direction
ACQUIRE_FRAMES        = 30         # valid V detections fused into one measurement (30 scans = about 3 s at 10 Hz)
ACQUIRE_SETTLE_S      = 0.6        # robot must be still for this long before measuring
ACQUIRE_TIMEOUT_S     = 10.0       # no V found for this long -> search / fail
STILL_LINEAR          = 0.02       # m/s   odom speed below this counts as "still"
STILL_ANGULAR         = 0.03       # rad/s
MAX_FRAME_SPREAD      = 0.03       # m   fused detections must agree within this (apex x, y std)

# ---- J. Search when the V is not visible ---------------------------------------
SEARCH_ENABLED        = True
SEARCH_STEPS_DEG      = [30.0, -60.0, 90.0, -120.0]   # relative turns from the start heading, tried in order

# ---- K. Real-robot test aids (used by v_nav.py) --------------------------
DRY_RUN               = False      # True: measure the V, print the plan (errors, stage point, push distance) and STOP.
                                   #       The robot never moves. Use this first on the real robot.
STEP_MODE             = False      # True: pause before every motion phase until you publish True on STEP_TOPIC
STEP_TOPIC            = "/dock/step"
ESTOP_TOPIC           = "/dock/estop"    # std_msgs/Bool: True = stop immediately and abort the run
SENSOR_TIMEOUT_S      = 0.5        # abort if /odom is older than this while docking
ROT_TIMEOUT_S         = 8.0        # a single rotation phase may take at most this long (then re-measure)
LOG_DIR               = "~/dock_logs"    # a CSV log of every run is written here ("" = no log)

# ---- L. After seating -----------------------------------------------------------
SEATED_DWELL_S        = 1.0        # hold still this long, then publish docked = True
TIMEOUT_TOTAL_S       = 120.0      # whole docking attempt limit


if (not STANDOFF_ONLY) and (STAGE_LIDAR_TO_APEX < RAIL_MOUTH_LIDAR_TO_APEX or STAGE_OCCLUDED < RAIL_MOUTH_LIDAR_TO_APEX):
    raise ValueError("staging distance is closer than the rail mouth: the bearings would already be inside the rails")


# =============================================================================
#  SMALL MATH HELPERS
# =============================================================================
def load_config(path):
    """
    Override the constants at the top of this file with the values of a YAML file (config/dock_params.yaml).
    Key = the constant's name, value = the new value. An unknown name or a wrong type stops the node with a clear message, so a typo
    can never silently leave a parameter at its old value. The values derived from other constants are recomputed afterwards.
    Returns the dict of what was changed.
    """
    import yaml
    with open(path) as f:
        data = yaml.safe_load(f) or {}
    g, changed = globals(), {}
    for key, new in data.items():
        old = g.get(key)
        if old is None or not key.isupper() or callable(old):
            raise ValueError("%s: '%s' is not a parameter of v_best.py" % (path, key))
        if isinstance(old, bool):
            ok = isinstance(new, bool)
        elif isinstance(old, (int, float)):
            ok = isinstance(new, (int, float)) and not isinstance(new, bool)
            new = float(new) if ok and isinstance(old, float) else new
        elif isinstance(old, tuple):
            ok = isinstance(new, (list, tuple))
            new = tuple(new) if ok else new
        else:
            ok = isinstance(new, type(old))
        if not ok:
            raise ValueError("%s: '%s' must be %s, got %r" % (path, key, type(old).__name__, new))
        g[key] = new
        changed[key] = new
    g["PLATE_FRONT_X_IN_BASE"] = g["CHASSIS_LENGTH"] / 2.0 + g["PLATE_GAP"] + g["PLATE_THICKNESS"]
    g["PORT_X_IN_BASE"] = g["PLATE_FRONT_X_IN_BASE"] - g["PORT_BEHIND_PLATE_FRONT"]
    g["V_OPENING"] = 2.0 * g["V_WING_LENGTH"] * math.sin(math.radians(g["V_INCLUDED_ANGLE_DEG"] / 2.0))
    g["STANDOFF_LIDAR_TO_APEX"] = g["STANDOFF_PORT_TO_APEX"] + (g["PORT_X_IN_BASE"] - g["LIDAR_X_IN_BASE"])
    g["MIN_ANGULAR_CMD"] = 2.0 * g["MIN_LINEAR_CMD"] / g["WHEELBASE"]
    return changed


def hold_range():
    """Lidar-to-apex distance (along the dock axis) at which the run ends: the standoff, or 'fully seated'."""
    return STANDOFF_LIDAR_TO_APEX if STANDOFF_ONLY else SEATED_LIDAR_TO_APEX - OVERDRIVE


def wrap(a):
    """Wrap an angle to (-pi, pi]."""
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def clip(x, lo, hi):
    return max(lo, min(hi, x))


def rot(yaw, x, y):
    """Rotate vector (x, y) by yaw (counter-clockwise)."""
    c, s = math.cos(yaw), math.sin(yaw)
    return c * x - s * y, s * x + c * y


# =============================================================================
#  V DETECTION
# =============================================================================
def scan_to_points(ranges, angle_min, angle_inc, range_min=0.0, range_max=1e9):
    """
    Convert a LaserScan to 2-D points in the ROBOT (base) frame, keeping only the
    returns that may belong to the V (inside V_MIN_RANGE..V_MAX_RANGE and the FOV).
    Points are returned ordered by beam angle.
    """
    r = np.asarray(ranges, dtype=float)
    ang = angle_min + np.arange(r.size) * angle_inc
    lo = max(range_min, V_MIN_RANGE)
    hi = min(range_max, V_MAX_RANGE)
    ok = np.isfinite(r) & (r >= lo) & (r <= hi)
    r, ang = r[ok], ang[ok] + LIDAR_YAW_IN_BASE          # beam angle expressed in the robot frame
    ang = (ang + np.pi) % (2 * np.pi) - np.pi
    fov = np.abs(ang) <= math.radians(V_FOV_DEG / 2.0)
    r, ang = r[fov], ang[fov]
    order = np.argsort(ang)
    r, ang = r[order], ang[order]
    x = r * np.cos(ang) + LIDAR_X_IN_BASE
    y = r * np.sin(ang) + LIDAR_Y_IN_BASE
    pts = np.column_stack([x, y])
    if SELF_FILTER_ENABLED and len(pts):
        pts = pts[~_in_plate_box(pts)]
    return pts


def _in_plate_box(pts):
    """True for points that lie on the robot's own plate / arm (robot frame), so they are not mistaken for dock parts."""
    m = SELF_FILTER_MARGIN
    return ((pts[:, 0] >= CHASSIS_LENGTH / 2.0 - m) & (pts[:, 0] <= PLATE_FRONT_X_IN_BASE + m)
            & (np.abs(pts[:, 1]) <= PLATE_WIDTH / 2.0 + m))


def count_plate_hits(ranges, angle_min, angle_inc):
    """How many beams hit the robot's own plate. A large number means the lidar plane is not above the plate."""
    r = np.asarray(ranges, dtype=float)
    ang = angle_min + np.arange(r.size) * angle_inc + LIDAR_YAW_IN_BASE
    ok = np.isfinite(r) & (r > 0.05) & (r < 0.8)
    pts = np.column_stack([r[ok] * np.cos(ang[ok]) + LIDAR_X_IN_BASE, r[ok] * np.sin(ang[ok]) + LIDAR_Y_IN_BASE])
    return int(np.sum(_in_plate_box(pts))) if len(pts) else 0


def _split_clusters(pts):
    """Split ordered points into objects wherever neighbouring points are far apart."""
    if len(pts) == 0:
        return []
    d = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    cuts = np.where(d > CLUSTER_GAP)[0] + 1
    return [c for c in np.split(pts, cuts) if len(c) >= MIN_CLUSTER_POINTS]


def _fit_line(p):
    """Total-least-squares line fit. Returns (centroid, unit direction, rms residual)."""
    c = p.mean(axis=0)
    u, s, vt = np.linalg.svd(p - c, full_matrices=False)
    d = vt[0]
    res = (p - c) @ np.array([-d[1], d[0]])
    return c, d, float(np.sqrt(np.mean(res ** 2)))


def _intersect(c1, d1, c2, d2):
    """Intersection of two lines (point + direction). None if (almost) parallel."""
    a = np.array([[d1[0], -d2[0]], [d1[1], -d2[1]]])
    if abs(np.linalg.det(a)) < 1e-6:
        return None
    t = np.linalg.solve(a, c2 - c1)
    return c1 + t[0] * d1


def _detect_v_corner(ranges, angle_min, angle_inc, range_min=0.0, range_max=1e9):
    """
    Look for the dock V in one scan (corner method: needs the whole V in view).

    Method (per cluster of neighbouring points):
        1. corner guess  = the point farthest from the chord joining the cluster ends
        2. fit one line to each side of the corner (total least squares)
        3. apex          = intersection of the two lines
        4. validate      = included angle, wing lengths, line RMS, apex close to corner point,
                           V opens TOWARDS the robot
        5. dock axis     = unit vector from apex along the bisector of the two wings (points out
                           of the dock, towards the robot)
    Returns dict(apex=(x,y), u=(x,y), angle_deg, wing_lengths, rms, n) in the ROBOT frame, or None.
    """
    pts = scan_to_points(ranges, angle_min, angle_inc, range_min, range_max)
    best, best_score = None, 1e9
    for c in _split_clusters(pts):
        a, b = c[0], c[-1]
        chord = b - a
        norm = np.linalg.norm(chord)
        if norm < 0.4 * V_OPENING:           # too small to be this V (chord ends = wing tips, about V_OPENING apart)
            continue
        n = np.array([-chord[1], chord[0]]) / norm
        k = int(np.argmax(np.abs((c - a) @ n)))
        trim = CORNER_TRIM_POINTS
        if k < MIN_CLUSTER_POINTS // 3 or k > len(c) - MIN_CLUSTER_POINTS // 3:
            continue                         # corner too close to an end: this is a straight line
        s1, s2 = c[:max(k - trim, 2) + 1], c[min(k + trim, len(c) - 2):]
        if len(s1) < 5 or len(s2) < 5:
            continue
        c1, d1, r1 = _fit_line(s1)
        c2, d2, r2 = _fit_line(s2)
        apex = _intersect(c1, d1, c2, d2)
        if apex is None or np.linalg.norm(apex - c[k]) > 0.06:
            continue
        # wing directions must point AWAY from the apex, towards the far ends of the cluster
        if (c[0] - apex) @ d1 < 0:
            d1 = -d1
        if (c[-1] - apex) @ d2 < 0:
            d2 = -d2
        ang = math.degrees(math.acos(clip(float(d1 @ d2), -1.0, 1.0)))
        l1 = float(np.max((s1 - apex) @ d1))
        l2 = float(np.max((s2 - apex) @ d2))
        if abs(ang - V_INCLUDED_ANGLE_DEG) > V_ANGLE_TOL_DEG:
            continue
        if not (V_WING_MIN_VISIBLE <= l1 <= V_WING_MAX_VISIBLE and V_WING_MIN_VISIBLE <= l2 <= V_WING_MAX_VISIBLE):
            continue
        if max(r1, r2) > LINE_RMS_MAX:
            continue
        u = d1 + d2
        u = u / np.linalg.norm(u)            # bisector, pointing out of the dock
        if (-apex) @ u <= 0:                 # robot (origin) must be on the open side of the V
            continue
        score = max(r1, r2) + abs(ang - V_INCLUDED_ANGLE_DEG) * 1e-3 + np.linalg.norm(apex) * 1e-3
        if score < best_score:
            best_score = score
            best = dict(apex=(float(apex[0]), float(apex[1])), u=(float(u[0]), float(u[1])),
                        angle_deg=ang, wing_lengths=(l1, l2), rms=max(r1, r2), n=len(c))
    return best



# -----------------------------------------------------------------------------
#  PIECEWISE-LINE DETECTOR (the method of your standalone v_best.py, which found the V on the robot)
#  dots -> groups -> straight pieces -> two neighbouring pieces that form the V. No limit on what else touches the V.
# -----------------------------------------------------------------------------
PC_BREAK, PC_SPLIT, PC_STRAIGHT, PC_GAP = 0.04, 0.03, 0.03, 0.15   # m: cluster gap, split limit, line RMS limit, wing-to-vertex gap
PC_WING_TOL = 0.10                 # m  wing length accepted: V_WING_LENGTH +- this
LAST_SEEN = []                     # V-like corners (angle, wings, apex) from the last scan, for the "why not found" printout


def _pc_pieces(P):
    d = P[-1] - P[0]
    dist = np.abs(d[0] * (P[:, 1] - P[0, 1]) - d[1] * (P[:, 0] - P[0, 0])) / (np.linalg.norm(d) + 1e-9)
    i = int(np.argmax(dist))
    if dist[i] <= PC_SPLIT or i < 2 or len(P) - i < 3:
        return [P]
    return _pc_pieces(P[:i + 1]) + _pc_pieces(P[i:])


def _detect_v_pieces(ranges, angle_min, angle_inc, range_min=0.0, range_max=1e9):
    global LAST_SEEN
    LAST_SEEN = []
    P = scan_to_points(ranges, angle_min, angle_inc, range_min, range_max)
    if len(P) < 6:
        return None
    cut = np.where(np.linalg.norm(np.diff(P, axis=0), axis=1) > PC_BREAK)[0] + 1
    groups = [g for g in np.split(P, cut) if len(g) >= 6]
    eye = np.array([LIDAR_X_IN_BASE, LIDAR_Y_IN_BASE])
    best, best_err = None, 1e9
    for g in groups:
        seg = []
        for s_ in _pc_pieces(g):
            c, d, rms = _fit_line(s_)
            seg.append((s_, c, d, rms))
        for (s1, c1, d1, e1), (s2, c2, d2, e2) in zip(seg, seg[1:]):
            m = np.array([[d1[0], -d2[0]], [d1[1], -d2[1]]])
            if e1 > PC_STRAIGHT or e2 > PC_STRAIGHT or abs(np.linalg.det(m)) < 0.2:
                continue
            v = c1 + np.linalg.solve(m, c2 - c1)[0] * d1
            f1 = max((s1[0], s1[-1]), key=lambda q: np.linalg.norm(q - v))
            f2 = max((s2[0], s2[-1]), key=lambda q: np.linalg.norm(q - v))
            if np.linalg.norm(f1 - v) < 1e-6 or np.linalg.norm(f2 - v) < 1e-6:
                continue
            u1, u2 = (f1 - v) / np.linalg.norm(f1 - v), (f2 - v) / np.linalg.norm(f2 - v)
            ang = math.degrees(math.acos(clip(float(u1 @ u2), -1.0, 1.0)))
            arms = (float(np.linalg.norm(f1 - v)), float(np.linalg.norm(f2 - v)))
            gap = max(min(np.linalg.norm(q - v) for q in (s1[0], s1[-1])), min(np.linalg.norm(q - v) for q in (s2[0], s2[-1])))
            b = u1 + u2
            if np.linalg.norm(b) < 1e-9:
                continue
            b = b / np.linalg.norm(b)
            if 50 < ang < 140:
                LAST_SEEN.append((ang, arms, (float(v[0]), float(v[1]))))
            good = (abs(ang - V_INCLUDED_ANGLE_DEG) <= V_ANGLE_TOL_DEG
                    and all(abs(a - V_WING_LENGTH) <= PC_WING_TOL for a in arms)
                    and gap <= PC_GAP and float(b @ (eye - v)) > 0.2 * float(np.linalg.norm(eye - v)))
            err = abs(ang - V_INCLUDED_ANGLE_DEG)
            if good and err < best_err:
                best_err = err
                best = dict(apex=(float(v[0]), float(v[1])), u=(float(b[0]), float(b[1])), angle_deg=ang,
                            wing_lengths=arms, rms=max(e1, e2), n=len(g), method="pieces")
    return best


# -----------------------------------------------------------------------------
#  TEMPLATE FIT  (works even when the robot's own plate hides the middle of the V)
# -----------------------------------------------------------------------------
def _wing_dirs(phi):
    """Unit directions of the two wings for a dock whose open side faces direction phi (rad, robot frame)."""
    h = math.radians(V_INCLUDED_ANGLE_DEG / 2.0)
    return (math.cos(phi + h), math.sin(phi + h)), (math.cos(phi - h), math.sin(phi - h))


def _dist_to_wings(pts, ax, ay, phi):
    """Distance of every point to each of the two wing segments of a V with apex (ax, ay) and axis phi."""
    out = []
    for d in _wing_dirs(phi):
        rel = pts - np.array([ax, ay])
        t = np.clip(rel @ np.array(d), 0.0, V_WING_LENGTH)
        out.append(np.linalg.norm(rel - np.outer(t, d), axis=1))
    return out[0], out[1]


def _coarse_template_search(pts):
    """Brute-force search over apex position and axis angle; returns the best few DISTINCT candidates
    [(ax, ay, phi, score), ...] sorted by score (a single best guess is too fragile with only a few points)."""
    xs = np.arange(TPL_X_RANGE[0], TPL_X_RANGE[1] + 1e-9, TPL_GRID_STEP)
    ys = np.arange(TPL_Y_RANGE[0], TPL_Y_RANGE[1] + 1e-9, TPL_GRID_STEP)
    ph = math.pi + np.radians(np.arange(-TPL_ANGLE_RANGE_DEG, TPL_ANGLE_RANGE_DEG + 1e-9, TPL_ANGLE_STEP_DEG))
    gx, gy, gp = np.meshgrid(xs, ys, ph, indexing="ij")
    ax, ay, phi = gx.ravel(), gy.ravel(), gp.ravel()
    h = math.radians(V_INCLUDED_ANGLE_DEG / 2.0)
    tol = 2.0 * TPL_INLIER_DIST                                       # coarse grid: allow twice the tolerance
    score_all = np.zeros(len(ax))
    for start in range(0, len(ax), 3000):                              # chunks keep memory small
        sl = slice(start, start + 3000)
        a = np.stack([ax[sl], ay[sl]], axis=1)                         # (M, 2)
        rel = pts[None, :, :] - a[:, None, :]                          # (M, N, 2)
        counts, dsum = [], 0.0
        for sgn in (1.0, -1.0):
            d = np.stack([np.cos(phi[sl] + sgn * h), np.sin(phi[sl] + sgn * h)], axis=1)   # (M, 2)
            t = np.clip(np.einsum("mnk,mk->mn", rel, d), 0.0, V_WING_LENGTH)
            dist = np.linalg.norm(rel - t[..., None] * d[:, None, :], axis=2)              # (M, N)
            inl = dist < tol
            counts.append(inl.sum(axis=1))
            dsum = dsum + np.where(inl, dist, 0.0).sum(axis=1) / tol
        ok = np.minimum(counts[0], counts[1]) >= TPL_MIN_WING_INLIERS
        score_all[sl] = np.where(ok, counts[0] + counts[1] - 0.3 * dsum, 0.0)
    cands = []
    for i in np.argsort(-score_all)[:400]:
        if score_all[i] <= 0.0 or len(cands) >= TPL_CANDIDATES:
            break
        if all(math.hypot(ax[i] - c[0], ay[i] - c[1]) > 0.05 or abs(wrap(phi[i] - c[2])) > math.radians(8)
               for c in cands):
            cands.append((float(ax[i]), float(ay[i]), float(phi[i]), float(score_all[i])))
    return cands


def _refine_template(pts, pose):
    """Levenberg-Marquardt on (ax, ay, phi) using only points that currently lie within 4 cm of a wing."""
    p = np.array(pose, dtype=float)
    lam = 1e-3

    def residuals(q):
        d1, d2 = _dist_to_wings(pts, *q)
        d = np.minimum(d1, d2)
        return np.where(d < 0.04, d, 0.0)             # points far from the template do not pull on the fit

    r = residuals(p)
    cost = float(r @ r)
    for _ in range(25):
        J = np.zeros((len(pts), 3))
        for k, eps in enumerate((1e-4, 1e-4, 1e-4)):
            q = p.copy()
            q[k] += eps
            J[:, k] = (residuals(q) - r) / eps
        A = J.T @ J + lam * np.eye(3)
        try:
            step = -np.linalg.solve(A, J.T @ r)
        except np.linalg.LinAlgError:
            break
        q = p + step
        rq = residuals(q)
        cq = float(rq @ rq)
        if cq < cost:
            p, r, cost, lam = q, rq, cq, max(lam * 0.3, 1e-6)
            if np.max(np.abs(step)) < 1e-5:
                break
        else:
            lam *= 10.0
    return p


def _plate_shadow_half_angle():
    """Half-width (rad) of the cone that the robot's own plate hides from the lidar."""
    return math.atan2(PLATE_WIDTH / 2.0 + SHADOW_MARGIN, PLATE_FRONT_X_IN_BASE - LIDAR_X_IN_BASE)


def _template_coverage(pts, pose, shadow):
    """Share of the template wing (only where the lidar could see it) that has a measured point close by."""
    ax, ay, phi = pose
    seen = total = 0
    lidar = np.array([LIDAR_X_IN_BASE, LIDAR_Y_IN_BASE])
    for d in _wing_dirs(phi):
        for t in np.arange(0.0, V_WING_LENGTH, 0.01):
            q = np.array([ax, ay]) + t * np.array(d)
            v = q - lidar
            rng_, brg = float(np.hypot(*v)), math.atan2(v[1], v[0])
            if rng_ < V_MIN_RANGE or rng_ > V_MAX_RANGE or abs(brg) > math.radians(V_FOV_DEG / 2.0):
                continue
            if shadow is not None and abs(brg) < shadow:
                continue                                   # hidden by the plate: neither expected nor missing
            total += 1
            if np.min(np.linalg.norm(pts - q, axis=1)) < 2.0 * TPL_INLIER_DIST:
                seen += 1
    return (seen / total) if total else 0.0, total


def _validate_template(pts, pose, occluded):
    """Refine one candidate and apply all acceptance checks. Returns (quality, detection dict) or None."""
    ax, ay, phi = _refine_template(pts, pose)
    d1, d2 = _dist_to_wings(pts, ax, ay, phi)
    in1, in2 = d1 < TPL_INLIER_DIST, d2 < TPL_INLIER_DIST
    if in1.sum() < TPL_MIN_WING_INLIERS or in2.sum() < TPL_MIN_WING_INLIERS:
        return None
    rms = float(np.sqrt(np.mean(np.minimum(d1, d2)[in1 | in2] ** 2)))
    if rms > LINE_RMS_MAX:
        return None
    u = np.array([math.cos(phi), math.sin(phi)])
    if (-np.array([ax, ay])) @ u <= 0:
        return None
    cov, expected = _template_coverage(pts, (ax, ay, phi), _plate_shadow_half_angle() if occluded else None)
    if expected < 6 or cov < TPL_MIN_COVERAGE:
        return None
    lens = [float(np.max((pts[m] - np.array([ax, ay])) @ np.array(d))) for d, m in zip(_wing_dirs(phi), (in1, in2))]
    quality = float((in1 | in2).sum()) * cov - rms / TPL_INLIER_DIST
    return quality, dict(apex=(float(ax), float(ay)), u=(float(u[0]), float(u[1])), angle_deg=V_INCLUDED_ANGLE_DEG,
                         wing_lengths=(lens[0], lens[1]), rms=rms, n=int((in1 | in2).sum()), method="template")


def _detect_v_template(ranges, angle_min, angle_inc, range_min, range_max, occluded):
    """Fit the known V (angle, wing length) directly to the points. Slower than the corner method but needs
    only part of each wing, so it still works when the plate hides the middle of the V."""
    pts = scan_to_points(ranges, angle_min, angle_inc, range_min, range_max)
    if len(pts) < 2 * TPL_MIN_WING_INLIERS:
        return None
    if len(pts) > 120:                                   # keep the brute-force search cheap
        pts = pts[np.linspace(0, len(pts) - 1, 120).astype(int)]
    best = None
    for cand in _coarse_template_search(pts):
        res = _validate_template(pts, cand[:3], occluded)
        if res is not None and (best is None or res[0] > best[0]):
            best = res
    return None if best is None else best[1]


def plate_is_occluding(ranges, angle_min, angle_inc):
    """True when the lidar plane is level with the robot's own plate (decided from the scan itself in 'auto')."""
    if PLATE_OCCLUSION_MODE == "on":
        return True
    if PLATE_OCCLUSION_MODE == "off":
        return False
    return count_plate_hits(ranges, angle_min, angle_inc) >= PLATE_HIT_THRESHOLD


def detect_v(ranges, angle_min, angle_inc, range_min=0.0, range_max=1e9):
    """
    Find the dock V in one scan.  Chooses the method automatically:
        plate NOT in the lidar plane -> corner method (fast, needs the whole V);
                                        if it fails and TPL_FALLBACK_WHEN_CLEAR, try the template fit
        plate IN the lidar plane     -> template fit (needs only the outer parts of the wings)
    Returns dict(apex, u, angle_deg, wing_lengths, rms, n) in the robot frame, or None.
    """
    occluded = plate_is_occluding(ranges, angle_min, angle_inc)
    det = None
    if not occluded:
        det = _detect_v_corner(ranges, angle_min, angle_inc, range_min, range_max)      # most accurate apex
        if det is None:
            det = _detect_v_pieces(ranges, angle_min, angle_inc, range_min, range_max)  # proven fallback: tolerates other objects touching the V
        if det is None and not TPL_FALLBACK_WHEN_CLEAR:
            return None
    if det is None:
        det = _detect_v_template(ranges, angle_min, angle_inc, range_min, range_max, occluded)
    if det is not None:
        det["occluded"] = occluded
    return det


def fuse_detections(frames):
    """Median apex + circular-mean axis over several detections. Returns (dict, spread) or (None, spread)."""
    ax = np.array([f["apex"] for f in frames])
    ux = np.array([f["u"] for f in frames])
    apex = np.median(ax, axis=0)
    u = ux.mean(axis=0)
    u = u / np.linalg.norm(u)
    spread = float(np.max(np.std(ax, axis=0)))
    occluded = sum(1 for f in frames if f.get("occluded")) > len(frames) / 2.0
    return dict(apex=(float(apex[0]), float(apex[1])), u=(float(u[0]), float(u[1])), occluded=occluded), spread


def dock_errors(apex, u):
    """
    From a dock pose in the robot frame compute what the controller needs.
        heading_err : angle the robot must turn to face straight into the dock   (rad)
        lateral     : sideways offset of the lidar from the dock axis            (m)
        along       : distance of the lidar from the apex measured ALONG the axis (m)
    """
    apex = np.array(apex)
    u = np.array(u)
    lidar = np.array([LIDAR_X_IN_BASE, LIDAR_Y_IN_BASE])
    r = lidar - apex
    along = float(r @ u)
    lateral = float(u[0] * r[1] - u[1] * r[0])
    heading_err = math.atan2(-u[1], -u[0])   # robot heading is 0 in its own frame; it must face -u
    return heading_err, lateral, along


# =============================================================================
#  ROTATION HELPER  (pulse-and-settle, because the motors have a dead-band)
# =============================================================================
class PulseRotator:
    """
    Rotate in place to make a yaw error zero when the motors cannot turn slower than
    MIN_ANGULAR_CMD.  Far from the target it turns continuously; close to the target it
    fires short pulses at MIN_ANGULAR_CMD, waits for the robot to stop, re-reads the yaw,
    and repeats.  Each pulse only covers ROT_PULSE_FRACTION of the remaining error so it
    converges from one side instead of oscillating.
    """

    def __init__(self):
        self.phase = "idle"
        self.t_end = 0.0
        self.w = 0.0
        self.t0 = None

    def reset(self):
        self.phase, self.t_end, self.w, self.t0 = "idle", 0.0, 0.0, None

    def step(self, t, err):
        """err = target_yaw - current_yaw (rad).  Returns (angular_cmd, finished)."""
        tol = math.radians(ROT_TOL_DEG)
        if self.t0 is None:
            self.t0 = t
        if t - self.t0 > ROT_TIMEOUT_S:          # never spin forever: hand back to the re-measure loop
            return 0.0, True
        if self.phase == "pulse":
            if t < self.t_end:
                return self.w, False
            self.phase, self.t_end = "settle", t + ROT_SETTLE_S
            return 0.0, False
        if self.phase == "settle":
            if t < self.t_end:
                return 0.0, False
            self.phase = "idle"
        if abs(err) <= tol:
            return 0.0, True
        sign = 1.0 if err > 0 else -1.0
        if abs(err) > math.radians(ROT_COARSE_DEG):
            w = clip(ROT_KP * abs(err), MIN_ANGULAR_CMD, MAX_ANGULAR)
            return sign * w, False
        dur = clip(ROT_PULSE_FRACTION * abs(err) / MIN_ANGULAR_CMD, ROT_PULSE_MIN_S, ROT_PULSE_MAX_S)
        self.w, self.t_end, self.phase = sign * MIN_ANGULAR_CMD, t + dur, "pulse"
        return self.w, False


# =============================================================================
#  DOCKING STATE MACHINE
# =============================================================================
class DockingController:
    """
    Call update() every control tick.

        scan : None (no new scan this tick) or (ranges, angle_min, angle_inc, range_min, range_max)
        odom : (x, y, yaw, v, w) in the continuous odom frame
        returns (linear_cmd, angular_cmd, status_text)

    After finishing, `state` is DONE or FAIL and `report` holds the final errors.
    """

    IDLE, ACQUIRE, SEARCH_TURN, TURN_TO_STAGE, DRIVE_TO_STAGE, TURN_TO_DOCK, DOCK_RUN, \
        FINAL_APPROACH, SEATED, DONE, FAIL = (
            "IDLE", "ACQUIRE", "SEARCH_TURN", "TURN_TO_STAGE", "DRIVE_TO_STAGE", "TURN_TO_DOCK", "DOCK_RUN",
            "FINAL_APPROACH", "SEATED", "DONE", "FAIL")

    def __init__(self):
        self.state = self.IDLE
        self.rot = PulseRotator()
        self.report = None
        self.fail_reason = ""
        self._reset_run()

    # ------------------------------------------------------------------ control
    def _reset_run(self):
        self.t_start = None
        self.iter = 0
        self.frames = []
        self.acq_start = None
        self.still_since = None
        self.search_idx = 0
        self.search_base_yaw = 0.0
        self.apex_odom = None            # dock apex in the odom frame (x, y)
        self.axis_odom = None            # unit vector pointing out of the dock, odom frame
        self.dock_yaw_odom = 0.0         # heading the robot must have to face into the dock
        self.stage_xy = None
        self.stage_yaw = 0.0
        self.far_tries = 0
        self.first_fix = True            # the first V measurement of the run (later ones are the far-approach / fine-trim fixes)
        self.trim_tries = 0
        self.trim_note = ""
        self.reacquire_pending = False   # True while the robot is on its way to the docking region from far away
        self.align_dist = 0.0            # lidar-to-apex distance of the alignment point inside the docking region
        self.final_start = None
        self.final_dist = 0.0
        self.final_t0 = 0.0
        self.seated_t0 = None
        self.final_frames = []
        self.contact = False
        self.last_cmd_t = -1e9           # last time a non-zero command was issued
        self.occ_scans = 0               # scans (while looking for the V) that showed the robot's own plate in the lidar plane
        self.last_measure = None         # last fused V measurement: heading_err, lateral, along
        self.last_occluded = False       # was the plate hiding part of the V in that measurement?
        self.plan_text = ""              # filled in DRY_RUN
        self.plan_info = ""              # one-line description of the plan, logged when the V is fixed
        self.crosschecks = []            # lidar-versus-encoder comparison, one entry per re-measurement
        self.last_meas_pose = None       # odom pose (x, y, yaw) at the last V measurement
        self.wd_state, self.wd_best = None, None                       # wrong-way watchdog
        self.fuse_streak = 0                                           # consecutive scans rejected by the fusion gate
        self.fuse_n = self.fuse_applied = self.fuse_rejected = 0       # live lidar+odom fusion statistics
        self.fuse_max_pos = self.fuse_max_dir = 0.0

    def start(self, t):
        self._reset_run()
        self.report, self.fail_reason = None, ""
        self.rot.reset()
        self.t_start = t
        self._goto(self.ACQUIRE, t)

    def _goto(self, state, t):
        self.state = state
        self.rot.reset()
        if state == self.ACQUIRE:
            self.frames, self.acq_start, self.still_since = [], t, None

    def _fail(self, reason):
        self.state, self.fail_reason = self.FAIL, reason

    def abort(self, reason):
        """Stop the run from outside (e-stop, sensor time-out)."""
        if self.state not in (self.IDLE, self.DONE, self.FAIL):
            self._fail(reason)

    def update(self, t, scan, odom, contact=False):
        x, y, yaw, v, w = odom
        self.contact = bool(contact)
        if self.state in (self.IDLE, self.DONE, self.FAIL):
            return 0.0, 0.0, self._status()
        if self.t_start is not None and t - self.t_start > TIMEOUT_TOTAL_S:
            self._fail("total timeout")
            return 0.0, 0.0, self._status()

        if (LIVE_FUSION and SCAN_ONCE_THEN_ODOM and scan is not None and not DRY_RUN and self.apex_odom is not None
                and self.state in (self.TURN_TO_STAGE, self.DRIVE_TO_STAGE, self.TURN_TO_DOCK, self.DOCK_RUN)):
            self._fuse_live(scan, odom)

        cmd = (0.0, 0.0)
        if self.state == self.ACQUIRE:
            cmd = self._do_acquire(t, scan, odom)
        elif self.state == self.SEARCH_TURN:
            cmd = self._do_search_turn(t, odom)
        elif self.state == self.TURN_TO_STAGE:
            cmd = self._do_turn_to_stage(t, odom)
        elif self.state == self.DRIVE_TO_STAGE:
            cmd = self._do_drive_to_stage(t, odom)
        elif self.state == self.TURN_TO_DOCK:
            cmd = self._do_turn_to_dock(t, odom)
        elif self.state == self.DOCK_RUN:
            cmd = self._do_dock_run(t, odom)
        elif self.state == self.FINAL_APPROACH:
            cmd = self._do_final(t, odom)
        elif self.state == self.SEATED:
            cmd = self._do_seated(t, scan, odom)
        if abs(cmd[0]) > 1e-3 or abs(cmd[1]) > 1e-3:
            self.last_cmd_t = t
            if self._wrong_way(odom):
                return 0.0, 0.0, self._status()
        return cmd[0], cmd[1], self._status()

    def _wrong_way(self, odom):
        """Stop at once if the robot is clearly moving AWAY from where the current phase is sending it
        (reversed motor, swapped wheels, or odometry whose sign disagrees with the real motion)."""
        if not SCAN_ONCE_THEN_ODOM or self.apex_odom is None or self.stage_xy is None:
            return False
        x, y, yaw = odom[0], odom[1], odom[2]
        if self.state == self.TURN_TO_STAGE:
            if math.hypot(self.stage_xy[0] - x, self.stage_xy[1] - y) < 0.12:
                self.wd_state = None                       # target is almost under the robot: its bearing is meaningless
                return False
            val, lim, what = abs(math.degrees(wrap(math.atan2(self.stage_xy[1] - y, self.stage_xy[0] - x) - yaw))), WRONG_WAY_DEG, "deg"
        elif self.state == self.TURN_TO_DOCK:
            val, lim, what = abs(math.degrees(wrap(self.stage_yaw - yaw))), WRONG_WAY_DEG, "deg"
        elif self.state == self.DRIVE_TO_STAGE:
            val, lim, what = math.hypot(self.stage_xy[0] - x, self.stage_xy[1] - y), WRONG_WAY_M, "m"
        elif self.state == self.DOCK_RUN:
            val, lim, what = self._along_now(odom) - STANDOFF_LIDAR_TO_APEX, WRONG_WAY_M, "m"
        else:
            return False
        if self.wd_state != self.state:
            self.wd_state, self.wd_best = self.state, val
        self.wd_best = min(self.wd_best, val)
        if val > self.wd_best + lim:
            self._fail("moving the WRONG WAY in %s: the error grew from %.2f to %.2f %s. Check motor direction / left-right wiring, "
                       "the sign of /odom, and LIDAR_YAW_IN_BASE" % (self.state, self.wd_best, val, what))
            return True
        return False

    # ------------------------------------------------------------------ ACQUIRE
    def _do_acquire(self, t, scan, odom):
        """Stand still, collect ACQUIRE_FRAMES valid V detections, fuse them, decide what to do next."""
        x, y, yaw, v, w = odom
        if abs(v) > STILL_LINEAR or abs(w) > STILL_ANGULAR:
            self.still_since = None
            return 0.0, 0.0
        if self.still_since is None:
            self.still_since = t
        if t - self.still_since < ACQUIRE_SETTLE_S or t - self.last_cmd_t < ACQUIRE_SETTLE_S:
            return 0.0, 0.0
        if scan is not None:
            if plate_is_occluding(*scan[:3]):
                self.occ_scans += 1
            det = detect_v(*scan)
            if det is not None:
                self.frames.append(det)
        if len(self.frames) >= ACQUIRE_FRAMES:
            fused, spread = fuse_detections(self.frames[-ACQUIRE_FRAMES:])      # median apex of the last ACQUIRE_FRAMES scans
            if spread > MAX_FRAME_SPREAD:
                self.frames = self.frames[-2:]           # detections disagree: keep the newest, measure again
                return 0.0, 0.0
            self._decide(t, fused, odom)
            return 0.0, 0.0
        if t - self.acq_start > ACQUIRE_TIMEOUT_S:
            if self.occ_scans > 0 and len(self.frames) == 0:
                # turning will not help: the plate is in the lidar plane and hides the V. Do not guess, do not drive.
                self._fail("V not found and the robot's own plate is in the lidar plane (lidar not above the plate top)")
            elif SEARCH_ENABLED and self.search_idx < len(SEARCH_STEPS_DEG):
                if self.search_idx == 0:
                    self.search_base_yaw = yaw
                self._goto(self.SEARCH_TURN, t)
            else:
                self._fail("V marker not found")
        return 0.0, 0.0

    def _decide(self, t, fused, odom):
        """Turn the fused V measurement into odom-frame targets and choose the next state."""
        x, y, yaw, v, w = odom
        apex_b, u_b = fused["apex"], fused["u"]
        head_err, lateral, along = dock_errors(apex_b, u_b)

        # cross-check: where did the encoders say the dock moved to, compared with where the lidar sees it now?
        if self.apex_odom is not None and self.last_measure is not None and self.last_meas_pose is not None:
            self._cross_check(odom, apex_b, u_b, along, lateral)
        self.last_meas_pose = (x, y, yaw)

        # remember the dock in the (continuous) odom frame: from now on odometry alone is used
        ax, ay = rot(yaw, *apex_b)
        ux, uy = rot(yaw, *u_b)
        self.apex_odom = (x + ax, y + ay)
        self.axis_odom = (ux, uy)
        self.dock_yaw_odom = wrap(yaw + head_err)
        self.last_measure = dict(heading_err=head_err, lateral=lateral, along=along)
        self.last_occluded = bool(fused.get("occluded"))

        if DRY_RUN:
            self._dry_run_plan(apex_b, u_b, head_err, lateral, along)
            return
        occluded = bool(fused.get("occluded"))
        stage = STANDOFF_LIDAR_TO_APEX if STANDOFF_ONLY else (STAGE_OCCLUDED if occluded else STAGE_LIDAR_TO_APEX)
        # plate hides part of the V: a measurement from far away is the least accurate one, so measure again from closer
        too_far = occluded and along > stage + OCCLUDED_RECHECK_MARGIN
        range_ok = (not STANDOFF_ONLY) or abs(along - stage) <= STANDOFF_RANGE_TOL
        range_acc = (not STANDOFF_ONLY) or abs(along - stage) <= STANDOFF_RANGE_TOL_ACCEPT
        good = (abs(lateral) <= LATERAL_TOL_FINAL and abs(head_err) <= math.radians(HEADING_TOL_FINAL)
                and not too_far and range_ok)
        acceptable = (abs(lateral) <= LATERAL_TOL_ACCEPT and abs(head_err) <= math.radians(HEADING_TOL_ACCEPT)
                      and range_acc)
        out_of_tries = self.iter >= MAX_ALIGN_ITERATIONS

        if SCAN_ONCE_THEN_ODOM:
            self.reacquire_pending = False
            if along > START_MAX_LIDAR_TO_APEX + 0.03 and self.trim_tries == 0:
                if not FAR_APPROACH or along > FAR_MAX_LIDAR_TO_APEX:
                    self._fail("robot is %.2f m (lidar to apex) from the V: start within %.2f m of it (START_MAX_LIDAR_TO_APEX)"
                               % (along, START_MAX_LIDAR_TO_APEX if not FAR_APPROACH else FAR_MAX_LIDAR_TO_APEX))
                    return
                self.far_tries += 1
                if self.far_tries > 3:
                    self._fail("still %.2f m from the V after %d approaches: odometry and lidar do not agree" % (along, self.far_tries - 1))
                    return
                self.reacquire_pending = True     # go to the edge of the docking region first, then measure the V again from there
            if self.first_fix and along < stage - START_MIN_MARGIN:
                self._fail("robot is only %.2f m from the V, closer than the %.2f m stand-off and it cannot reverse: move it back"
                           % (along, stage))
                return
            # alignment point = inside the docking region: ON the dock axis, at the distance the robot already is at (never behind it)
            if self.trim_tries > 0 and along < stage + 0.02:
                self.align_dist = along                # fine trim: already at the stand-off range, correct sideways / heading only
            else:
                self.align_dist = clip(along, stage, START_MAX_LIDAR_TO_APEX)
            self.first_fix = False
        else:
            self.align_dist = stage
        # staging / alignment point: lidar sits on the dock axis `align_dist` metres from the apex, robot facing the dock
        k = self.align_dist + LIDAR_X_IN_BASE
        self.stage_xy = (self.apex_odom[0] + k * ux, self.apex_odom[1] + k * uy)
        self.stage_yaw = self.dock_yaw_odom
        dist = math.hypot(self.stage_xy[0] - x, self.stage_xy[1] - y)
        sb = rot(-yaw, self.stage_xy[0] - x, self.stage_xy[1] - y)
        self.plan_info = ("V fixed from %d scans: apex %.3f, %.3f m in the robot frame (bearing %+.1f deg, lidar-to-apex along the axis %.3f m, "
                          "lateral %+.1f mm). To face the dock the robot must turn %+.1f deg. Alignment point: %.3f m ahead, %+.3f m left "
                          "of the robot (bearing %+.1f deg), stand-off %.3f m"
                          % (len(self.frames), apex_b[0], apex_b[1], math.degrees(math.atan2(apex_b[1], apex_b[0])), along, lateral * 1e3,
                             math.degrees(head_err), sb[0], sb[1], math.degrees(math.atan2(sb[1], sb[0])), stage))

        # A sideways error smaller than REALIGN_MIN_DIST cannot be corrected by these motors (min speed ~0.2 m/s).
        # If the heading is already fine there is nothing left to improve: let the rails finish the job.
        cannot_improve = dist < REALIGN_MIN_DIST and abs(head_err) <= math.radians(HEADING_TOL_FINAL)
        if good or (acceptable and not too_far and (out_of_tries or cannot_improve)):
            if STANDOFF_ONLY:
                self._goto(self.SEATED, t)               # standoff reached: hold still, take a last look, report
                return
            travel = along - SEATED_LIDAR_TO_APEX + OVERDRIVE
            if not (0.0 < travel <= MAX_FINAL_TRAVEL):
                self._fail("final travel %.2f m out of range (check SEATED_LIDAR_TO_APEX)" % travel)
                return
            self.final_start = (x, y)
            self.final_dist = travel
            self.final_t0 = t
            self._goto(self.FINAL_APPROACH, t)
            return

        if SCAN_ONCE_THEN_ODOM:
            # the V is fixed in the odom frame now: go there on the encoders, never look again before arriving
            if dist < REALIGN_MIN_DIST:
                self._goto(self.TURN_TO_DOCK, t)
            else:
                self._goto(self.TURN_TO_STAGE, t)
            return

        self.iter += 1
        if out_of_tries:
            self._fail("could not align: lateral %.3f m, heading %.1f deg after %d tries"
                       % (lateral, math.degrees(head_err), MAX_ALIGN_ITERATIONS))
            return
        self._goto(self.TURN_TO_DOCK if dist < REALIGN_MIN_DIST else self.TURN_TO_STAGE, t)

    def _fuse_live(self, scan, odom):
        """
        Odometry + lidar, fused while the robot moves (complementary filter on the dock pose in the odom frame).
          prediction : the stored dock pose (apex_odom, axis_odom) seen from the robot's current odom pose
          measurement: the V found in this scan
          update     : stored pose += gain * (measured - stored), only if the two agree within the gate (else the scan is ignored
                       and counted as a reject - that is the lidar-vs-encoder disagreement the report shows)
        Odometry gives the smooth short-term motion, the lidar removes its slow drift / wheel-scale error.
        The staging point and the target heading are recomputed from the corrected dock pose, so the robot steers to it.
        """
        x, y, yaw, v, w = odom
        if abs(w) > FUSE_MAX_ANGULAR:
            return
        det = detect_v(*scan)
        if det is None:
            return
        ax, ay = rot(yaw, *det["apex"])
        mx, my = x + ax, y + ay                                              # measured apex, odom frame
        ux, uy = rot(yaw, *det["u"])                                         # measured axis, odom frame
        d_pos = math.hypot(mx - self.apex_odom[0], my - self.apex_odom[1])
        d_dir = math.degrees(wrap(math.atan2(uy, ux) - math.atan2(self.axis_odom[1], self.axis_odom[0])))
        self.fuse_n += 1
        self.fuse_max_pos = max(self.fuse_max_pos, d_pos)
        self.fuse_max_dir = max(self.fuse_max_dir, abs(d_dir))
        if d_pos > FUSE_GATE_M or abs(d_dir) > FUSE_GATE_DEG:
            self.fuse_rejected += 1
            self.fuse_streak = self.fuse_streak + 1 if (d_pos > FUSE_FAIL_M or abs(d_dir) > FUSE_FAIL_DEG) else 0
            if self.fuse_streak >= FUSE_MAX_REJECTS:
                self._fail("the lidar and the odometry disagree on where the V is (%.0f mm, %.0f deg) in %d scans in a row. The V is not "
                           "where the robot's motion says it should be: check LIDAR_YAW_IN_BASE (lidar 0 deg ray pointing backwards?), "
                           "the motor direction and the sign of /odom" % (d_pos * 1e3, abs(d_dir), self.fuse_streak))
            return
        self.fuse_streak = 0
        g = FUSE_GAIN_STILL if (abs(v) < STILL_LINEAR and abs(w) < STILL_ANGULAR) else FUSE_GAIN_MOVING
        self.apex_odom = (self.apex_odom[0] + g * (mx - self.apex_odom[0]), self.apex_odom[1] + g * (my - self.apex_odom[1]))
        ang = math.atan2(self.axis_odom[1], self.axis_odom[0]) + g * math.radians(d_dir)
        self.axis_odom = (math.cos(ang), math.sin(ang))
        self.fuse_applied += 1
        k = self.align_dist + LIDAR_X_IN_BASE
        self.stage_xy = (self.apex_odom[0] + k * self.axis_odom[0], self.apex_odom[1] + k * self.axis_odom[1])
        self.dock_yaw_odom = wrap(math.atan2(-self.axis_odom[1], -self.axis_odom[0]))
        self.stage_yaw = self.dock_yaw_odom

    def _cross_check(self, odom, apex_b, u_b, along, lateral):
        """
        Compare the encoders with the lidar after a movement.
        The previous V measurement is carried forward with the ODOMETRY: that predicts where the apex and the dock axis must
        appear now.  The new lidar measurement says where they really are.  If encoders and lidar are both right the two agree.
        """
        x, y, yaw, _v, _w = odom
        pa = rot(-yaw, self.apex_odom[0] - x, self.apex_odom[1] - y)            # predicted apex, robot frame
        pu = rot(-yaw, *self.axis_odom)                                          # predicted dock axis, robot frame
        d_pos = math.hypot(apex_b[0] - pa[0], apex_b[1] - pa[1])
        d_dir = math.degrees(wrap(math.atan2(u_b[1], u_b[0]) - math.atan2(pu[1], pu[0])))
        x0, y0, yaw0 = self.last_meas_pose
        l0, l1 = rot(yaw0, LIDAR_X_IN_BASE, LIDAR_Y_IN_BASE), rot(yaw, LIDAR_X_IN_BASE, LIDAR_Y_IN_BASE)
        enc_move = math.hypot((x + l1[0]) - (x0 + l0[0]), (y + l1[1]) - (y0 + l0[1]))     # how far the lidar moved (encoders)
        lid_move = math.hypot(self.last_measure["along"] - along, self.last_measure["lateral"] - lateral)   # (lidar)
        self.crosschecks.append(dict(enc_move=enc_move, lid_move=lid_move, d_pos=d_pos, d_dir=d_dir,
                                     yaw_turned=math.degrees(wrap(yaw - yaw0))))

    def _dry_run_plan(self, apex_b, u_b, head_err, lateral, along):
        """DRY_RUN: describe what the robot WOULD do, then finish without moving."""
        occluded = bool(self.last_occluded)
        stage = STANDOFF_LIDAR_TO_APEX if STANDOFF_ONLY else (STAGE_OCCLUDED if occluded else STAGE_LIDAR_TO_APEX)
        good = (abs(lateral) <= LATERAL_TOL_FINAL and abs(head_err) <= math.radians(HEADING_TOL_FINAL)
                and not (occluded and along > stage + OCCLUDED_RECHECK_MARGIN)
                and (not STANDOFF_ONLY or abs(along - stage) <= STANDOFF_RANGE_TOL))
        k = stage + LIDAR_X_IN_BASE
        sx, sy = apex_b[0] + k * u_b[0], apex_b[1] + k * u_b[1]
        lines = ["DRY RUN - the robot did NOT move",
                 "  V seen: apex at (%.3f, %.3f) m in the robot frame, lidar-to-apex along axis %.3f m"
                 % (apex_b[0], apex_b[1], along),
                 "  errors: lateral %+.1f mm | heading to face the dock %+.2f deg" % (lateral * 1e3, math.degrees(head_err)),
                 "  tolerances: lateral %.1f mm | heading %.1f deg" % (LATERAL_TOL_FINAL * 1e3, HEADING_TOL_FINAL),
                 "  plate hides part of the V: %s" % ("YES - template fit used, will re-measure from %.2f m" % stage
                                                      if occluded else "no (corner method)")]
        if STANDOFF_ONLY and good:
            lines.append("  plan: already at the %.2f m standoff and aligned -> nothing to do" % stage)
        elif STANDOFF_ONLY:
            lines.append("  plan: drive to the staging point (%.3f, %.3f) m ahead/left of the axle (distance %.3f m, bearing %.1f deg), "
                         "face the dock, re-measure; STOP with the lidar %.2f m from the apex (no push)"
                         % (sx, sy, math.hypot(sx, sy), math.degrees(math.atan2(sy, sx)), stage))
        elif good:
            lines.append("  plan: already aligned -> straight push of %.3f m at %.2f m/s"
                         % (along - SEATED_LIDAR_TO_APEX + OVERDRIVE, FINAL_APPROACH_SPEED))
        else:
            lines.append("  plan: align first -> staging point (%.3f, %.3f) m ahead/left of the axle, distance %.3f m, "
                         "bearing %.1f deg; then re-measure; then push %.3f m"
                         % (sx, sy, math.hypot(sx, sy), math.degrees(math.atan2(sy, sx)),
                            stage - SEATED_LIDAR_TO_APEX + OVERDRIVE))
        self.plan_text = "\n".join(lines)
        self.state = self.DONE

    # ------------------------------------------------------------------ SEARCH
    def _do_search_turn(self, t, odom):
        x, y, yaw, v, w = odom
        target = wrap(self.search_base_yaw + math.radians(SEARCH_STEPS_DEG[self.search_idx]))
        wcmd, done = self.rot.step(t, wrap(target - yaw))
        if done:
            self.search_idx += 1
            self._goto(self.ACQUIRE, t)
            self.acq_start = t - ACQUIRE_TIMEOUT_S * 0.5     # shorter wait at each search angle
        return 0.0, wcmd

    # ------------------------------------------------------------------ ALIGN
    def _do_turn_to_stage(self, t, odom):
        x, y, yaw, v, w = odom
        bearing = math.atan2(self.stage_xy[1] - y, self.stage_xy[0] - x)
        wcmd, done = self.rot.step(t, wrap(bearing - yaw))
        if done:
            self._goto(self.DRIVE_TO_STAGE, t)
        return 0.0, wcmd

    def _do_drive_to_stage(self, t, odom):
        x, y, yaw, v, w = odom
        dx, dy = self.stage_xy[0] - x, self.stage_xy[1] - y
        dist = math.hypot(dx, dy)
        bearing_err = wrap(math.atan2(dy, dx) - yaw)
        if dist <= max(BRAKE_LEAD_ALIGN, POSITION_TOL * 0.5) or abs(bearing_err) > math.radians(90):
            self._goto(self.TURN_TO_DOCK, t)         # arrived (or passed it)
            return 0.0, 0.0
        vcmd = clip(DRIVE_KP_DIST * dist, MIN_LINEAR_CMD, min(DRIVE_MAX_SPEED, MAX_LINEAR))
        wcmd = 0.0
        if abs(bearing_err) > math.radians(DRIVE_HEADING_DEADBAND_DEG):
            wcmd = clip(DRIVE_HEADING_KP * bearing_err, -DRIVE_MAX_STEER, DRIVE_MAX_STEER)
        return vcmd, wcmd

    def _do_turn_to_dock(self, t, odom):
        x, y, yaw, v, w = odom
        wcmd, done = self.rot.step(t, wrap(self.stage_yaw - yaw))
        if done:
            if SCAN_ONCE_THEN_ODOM and self.reacquire_pending:
                self.reacquire_pending = False
                self._goto(self.ACQUIRE, t)            # at the edge of the docking region: take a fresh, close-range V fix
            elif SCAN_ONCE_THEN_ODOM:
                # now aligned inside the docking region and facing the dock: run straight in along the axis
                along_now = self._along_now(odom)
                if STANDOFF_ONLY:
                    self._goto(self.SEATED if along_now - STANDOFF_LIDAR_TO_APEX <= BRAKE_LEAD_ALIGN else self.DOCK_RUN, t)
                else:
                    self.final_start = (odom[0], odom[1])
                    self.final_dist = along_now - SEATED_LIDAR_TO_APEX + OVERDRIVE
                    self.final_t0 = t
                    if not (0.0 < self.final_dist <= MAX_FINAL_TRAVEL):
                        self._fail("final travel %.2f m out of range (check SEATED_LIDAR_TO_APEX)" % self.final_dist)
                        return 0.0, 0.0
                    self._goto(self.FINAL_APPROACH, t)
            else:
                self._goto(self.ACQUIRE, t)           # re-measure the V from the new pose
        return 0.0, wcmd

    def _along_now(self, odom):
        """Lidar-to-apex distance along the dock axis, from odometry and the stored dock pose."""
        x, y, yaw = odom[0], odom[1], odom[2]
        lx, ly = rot(yaw, LIDAR_X_IN_BASE, LIDAR_Y_IN_BASE)
        return (x + lx - self.apex_odom[0]) * self.axis_odom[0] + (y + ly - self.apex_odom[1]) * self.axis_odom[1]

    def _do_dock_run(self, t, odom):
        """Inside the docking region, facing the dock: straight run along the axis to the stand-off point, heading held."""
        x, y, yaw, v, w = odom
        remaining = self._along_now(odom) - STANDOFF_LIDAR_TO_APEX
        ux, uy = self.axis_odom
        lx, ly = rot(yaw, LIDAR_X_IN_BASE, LIDAR_Y_IN_BASE)
        lateral = ux * (y + ly - self.apex_odom[1]) - uy * (x + lx - self.apex_odom[0])
        if abs(lateral) > FINAL_MAX_LATERAL_DRIFT:
            self._fail("drifted %.3f m sideways during the run into the dock" % lateral)
            return 0.0, 0.0
        if remaining <= BRAKE_LEAD_ALIGN:
            self._goto(self.SEATED, t)
            return 0.0, 0.0
        wcmd = 0.0
        e = wrap(self.dock_yaw_odom - yaw)
        if abs(e) > math.radians(FINAL_HEADING_DEADBAND_DEG):
            wcmd = clip(FINAL_HEADING_KP * e, -FINAL_MAX_STEER, FINAL_MAX_STEER)
        return clip(DRIVE_KP_DIST * remaining, MIN_LINEAR_CMD, min(DRIVE_MAX_SPEED, MAX_LINEAR)), wcmd

    # ------------------------------------------------------------------ FINAL PUSH
    def _do_final(self, t, odom):
        """Straight push into the dock using odometry only (the V is not used any more)."""
        x, y, yaw, v, w = odom
        # distance travelled along the dock axis and sideways drift from the starting line
        fx, fy = -self.axis_odom[0], -self.axis_odom[1]          # unit vector INTO the dock
        px, py = x - self.final_start[0], y - self.final_start[1]
        travelled = px * fx + py * fy
        drift = px * (-fy) + py * fx
        if self.contact:
            self._goto(self.SEATED, t)
            return 0.0, 0.0
        if abs(drift) > FINAL_MAX_LATERAL_DRIFT:
            self._fail("drifted %.3f m sideways during final push" % drift)
            return 0.0, 0.0
        if t - self.final_t0 > FINAL_TIMEOUT_FACTOR * self.final_dist / FINAL_APPROACH_SPEED + 2.0:
            self._fail("final push timeout")
            return 0.0, 0.0
        if travelled >= self.final_dist - BRAKE_LEAD_FINAL:
            self.final_travelled = travelled
            self._goto(self.SEATED, t)
            return 0.0, 0.0
        wcmd = 0.0
        if FINAL_HEADING_HOLD:
            e = wrap(self.dock_yaw_odom - yaw)
            if abs(e) > math.radians(FINAL_HEADING_DEADBAND_DEG):
                wcmd = clip(FINAL_HEADING_KP * e, -FINAL_MAX_STEER, FINAL_MAX_STEER)
        return clip(FINAL_APPROACH_SPEED, MIN_LINEAR_CMD, MAX_LINEAR), wcmd

    # ------------------------------------------------------------------ SEATED
    def _do_seated(self, t, scan, odom):
        """Hold still, take a last look at the V (if it is still visible) and write the report."""
        if self.seated_t0 is None:
            self.seated_t0 = t
        if scan is not None:
            det = detect_v(*scan)
            if det is not None:
                self.final_frames.append(det)
        if t - self.seated_t0 >= SEATED_DWELL_S:
            if (SCAN_ONCE_THEN_ODOM and STANDOFF_ONLY and not DRY_RUN and self.trim_tries < FINE_TRIM_ATTEMPTS
                    and len(self.final_frames) >= 3):
                fused, _ = fuse_detections(self.final_frames)
                he, lat, along = dock_errors(fused["apex"], fused["u"])
                if not (abs(lat) <= MIR_Y_TOL and abs(math.degrees(he)) <= MIR_YAW_TOL_DEG and abs(along - hold_range()) <= MIR_X_TOL):
                    self.trim_tries += 1
                    self.trim_note = "FINE CORRECTION %d: SIDEWAYS %+.1f MM, ANGLE %+.1f DEG, DISTANCE %+.1f MM OUTSIDE THE MIR TOLERANCE" % (
                        self.trim_tries, lat * 1e3, math.degrees(he), (along - hold_range()) * 1e3)
                    self.final_frames, self.seated_t0 = [], None
                    self._goto(self.ACQUIRE, t)
                    return 0.0, 0.0
            self._finish(odom)
        return 0.0, 0.0

    def _finish(self, odom):
        x, y, yaw, v, w = odom
        # (1) odometry-based error against the dock axis we measured before the push
        ux, uy = self.axis_odom
        rx, ry = x - self.apex_odom[0], y - self.apex_odom[1]
        lx, ly = rot(yaw, LIDAR_X_IN_BASE, LIDAR_Y_IN_BASE)       # lidar offset rotated into the odom frame
        lidar = (rx + lx, ry + ly)
        rep = dict(
            odom_lateral_error_m=ux * lidar[1] - uy * lidar[0],
            odom_heading_error_deg=math.degrees(wrap(yaw - self.dock_yaw_odom)),
            odom_range_error_m=(lidar[0] * ux + lidar[1] * uy) - hold_range(),
            odom_plate_to_apex_m=(lidar[0] * ux + lidar[1] * uy) - (PORT_X_IN_BASE - LIDAR_X_IN_BASE),
            v_measured=False)
        # (2) true measurement with the lidar, if the V is still in view
        if len(self.final_frames) >= 3:
            fused, _ = fuse_detections(self.final_frames)
            he, lat, along = dock_errors(fused["apex"], fused["u"])
            rep.update(v_measured=True, v_lateral_error_m=lat, v_heading_error_deg=math.degrees(he),
                       v_range_error_m=along - hold_range(),
                       v_plate_to_apex_m=along - (PORT_X_IN_BASE - LIDAR_X_IN_BASE))
        self.report = rep
        self.state = self.DONE

    # ------------------------------------------------------------------ misc
    def _status(self):
        s = "%s" % self.state
        if self.state == self.ACQUIRE:
            s += " frames=%d/%d iter=%d" % (len(self.frames), ACQUIRE_FRAMES, self.iter)
        if self.state == self.FAIL:
            s += " (%s)" % self.fail_reason
        if self.last_measure is not None:
            s += " | last V: lat %+.1f mm head %+.1f deg along %.3f m" % (
                self.last_measure["lateral"] * 1e3, math.degrees(self.last_measure["heading_err"]),
                self.last_measure["along"])
        return s

    PHASE_TEXT = {"ACQUIRE": "SCANNING FOR THE V", "SEARCH_TURN": "TURNING TO SEARCH FOR THE V",
                  "TURN_TO_STAGE": "TURNING TOWARDS THE DOCKING REGION", "DRIVE_TO_STAGE": "DRIVING TO THE DOCKING REGION",
                  "TURN_TO_DOCK": "TURNING TO FACE THE DOCK", "DOCK_RUN": "DRIVING INTO THE DOCK",
                  "FINAL_APPROACH": "PUSHING INTO THE DOCK", "SEATED": "STOPPED - TAKING THE FINAL LIDAR CHECK"}

    def phase_text(self):
        return self.PHASE_TEXT.get(self.state, self.state)

    def progress_text(self, odom, t):
        """One clear line saying what the robot is doing right now (printed every second by v_nav)."""
        x, y, yaw, v, w = odom
        txt = "DOCKING IN PROGRESS | " + self.phase_text()
        if self.state == self.ACQUIRE:
            if abs(v) > STILL_LINEAR or abs(w) > STILL_ANGULAR:
                txt += " | WAITING FOR THE ROBOT TO STAND STILL"
            elif self.still_since is None or t - self.still_since < ACQUIRE_SETTLE_S:
                txt += " | SETTLING"
            else:
                txt += " | %d/%d SCANS WITH THE V" % (min(len(self.frames), ACQUIRE_FRAMES), ACQUIRE_FRAMES)
                if self.acq_start is not None and t - self.acq_start > 3.0 and not self.frames:
                    txt += " - NO V SEEN FOR %.0f S" % (t - self.acq_start)
        elif self.apex_odom is not None:
            if self.state in (self.TURN_TO_STAGE, self.DRIVE_TO_STAGE) and self.stage_xy is not None:
                txt += " | %.2f M TO THE DOCKING REGION" % math.hypot(self.stage_xy[0] - x, self.stage_xy[1] - y)
            if self.state == self.TURN_TO_DOCK:
                txt += " | %.0f DEG TO GO" % abs(math.degrees(wrap(self.stage_yaw - yaw)))
            if self.state in (self.DOCK_RUN, self.FINAL_APPROACH, self.SEATED, self.TURN_TO_STAGE, self.DRIVE_TO_STAGE, self.TURN_TO_DOCK):
                txt += " | PORT IS %.3f M FROM THE APEX (GOAL %.2f M)" % (
                    self._along_now(odom) - (PORT_X_IN_BASE - LIDAR_X_IN_BASE), STANDOFF_PORT_TO_APEX)
        if self.trim_tries:
            txt += " | FINE CORRECTION %d/%d" % (self.trim_tries, FINE_TRIM_ATTEMPTS)
        return txt

    def banner_lines(self):
        """Big, all-capitals result for the terminal."""
        bar = "#" * 64
        if self.state == self.FAIL:
            body = ["DOCKING FAILED", "REASON: " + self.fail_reason.upper()]
        elif DRY_RUN:
            body = ["DRY RUN FINISHED - THE ROBOT DID NOT MOVE"]
        elif self.state == self.DONE and self.report is not None:
            r = self.report
            use_lidar = r.get("v_measured")
            lat = r["v_lateral_error_m"] if use_lidar else r["odom_lateral_error_m"]
            head = r["v_heading_error_deg"] if use_lidar else r["odom_heading_error_deg"]
            rng = r["v_plate_to_apex_m"] if use_lidar else r["odom_plate_to_apex_m"]
            xerr = r["v_range_error_m"] if use_lidar else r["odom_range_error_m"]
            body = ["DOCKED", ("STOPPED AT THE STANDOFF - FEMALE PORT %.2f M FROM THE APEX" % STANDOFF_PORT_TO_APEX) if STANDOFF_ONLY
                    else "PUSHED IN - DOCKING COMPLETE",
                    "PORT-TO-APEX DISTANCE : %.3f M" % rng,
                    "LINEAR ACCURACY       : %.1f MM TOTAL POSITION ERROR" % (math.hypot(lat, xerr) * 1e3),
                    "   SIDEWAYS ERROR     : %+.1f MM   (MIR LIMIT +-%.0f MM)" % (lat * 1e3, MIR_Y_TOL * 1e3),
                    "   DISTANCE ERROR     : %+.1f MM   (MIR LIMIT +-%.0f MM)" % (xerr * 1e3, MIR_X_TOL * 1e3),
                    "ANGULAR ACCURACY      : %.2f DEG ERROR (%+.2f DEG, MIR LIMIT +-%.0f DEG)" % (abs(head), head, MIR_YAW_TOL_DEG),
                    "MIR-LEVEL ACCURACY    : %s" % ("YES - INSIDE ALL THREE LIMITS" if (abs(lat) <= MIR_Y_TOL and abs(xerr) <= MIR_X_TOL and abs(head) <= MIR_YAW_TOL_DEG)
                                                    else "NO - OUTSIDE AT LEAST ONE LIMIT"),
                    "MEASURED BY           : %s" % ("LIDAR (V) AFTER STOPPING" if use_lidar else "ODOMETRY (V NOT VISIBLE AT THE END)")]
        else:
            body = ["DOCKING NOT FINISHED"]
        return [bar] + ["##  " + b for b in body] + [bar]

    def report_text(self):
        """Final position and angular error, as required after every run."""
        if self.state == self.FAIL:
            return "DOCKING FAILED: %s" % self.fail_reason
        if self.plan_text:
            return self.plan_text
        if self.report is None:
            return "docking not finished"
        r = self.report
        out = ["STOPPED AT THE STANDOFF POINT (female port %.2f m from the apex = lidar %.3f m from the apex, no push)"
               % (STANDOFF_PORT_TO_APEX, STANDOFF_LIDAR_TO_APEX) if STANDOFF_ONLY else "DOCKING FINISHED",
               "  encoders (odometry) : lateral %+.1f mm | heading %+.2f deg | port-to-apex %.3f m (error %+.1f mm)"
               % (r["odom_lateral_error_m"] * 1e3, r["odom_heading_error_deg"], r["odom_plate_to_apex_m"],
                  r["odom_range_error_m"] * 1e3)]
        if r["v_measured"]:
            out.append("  lidar (V, final)    : lateral %+.1f mm | heading %+.2f deg | port-to-apex %.3f m (error %+.1f mm)"
                       % (r["v_lateral_error_m"] * 1e3, r["v_heading_error_deg"], r["v_plate_to_apex_m"], r["v_range_error_m"] * 1e3))
            out.append("  FINAL POSITION ERROR (lidar): lateral %+.1f mm, along the axis %+.1f mm | FINAL ANGULAR ERROR: %+.2f deg"
                       % (r["v_lateral_error_m"] * 1e3, r["v_range_error_m"] * 1e3, r["v_heading_error_deg"]))
            out.append("  encoder vs lidar at the end: lateral %+.1f mm | heading %+.2f deg | along %+.1f mm"
                       % ((r["odom_lateral_error_m"] - r["v_lateral_error_m"]) * 1e3,
                          r["odom_heading_error_deg"] - r["v_heading_error_deg"],
                          (r["odom_range_error_m"] - r["v_range_error_m"]) * 1e3))
        else:
            out.append("  lidar (V): V not visible at the end, encoder values only")
        bad = False
        for i, c in enumerate(self.crosschecks, 1):
            move_diff = abs(c["enc_move"] - c["lid_move"])
            flag = (c["d_pos"] > CROSSCHECK_TOL_M or abs(c["d_dir"]) > CROSSCHECK_TOL_DEG
                    or move_diff > max(CROSSCHECK_TOL_M, CROSSCHECK_MOVE_FRAC * c["enc_move"]))
            bad = bad or flag
            out.append("  cross-check %d: moved %.3f m by encoders / %.3f m by lidar (%+.0f mm) | turned %+.1f deg | dock position "
                       "lidar-vs-encoder %.0f mm, dock direction %+.1f deg%s"
                       % (i, c["enc_move"], c["lid_move"], (c["enc_move"] - c["lid_move"]) * 1e3, c["yaw_turned"],
                          c["d_pos"] * 1e3, c["d_dir"], "  <-- DISAGREE" if flag else ""))
        if r["v_measured"]:
            fin_flag = (abs(r["odom_lateral_error_m"] - r["v_lateral_error_m"]) > CROSSCHECK_TOL_M
                        or abs(r["odom_range_error_m"] - r["v_range_error_m"]) > CROSSCHECK_TOL_M
                        or abs(r["odom_heading_error_deg"] - r["v_heading_error_deg"]) > CROSSCHECK_TOL_DEG)
            bad = bad or fin_flag
        if self.fuse_n:
            out.append("  live fusion (odometry + lidar while moving): %d scans compared, %d applied, %d rejected by the gate | "
                       "largest lidar-vs-odometry difference %.0f mm, %.1f deg" % (self.fuse_n, self.fuse_applied, self.fuse_rejected,
                                                                                   self.fuse_max_pos * 1e3, self.fuse_max_dir))
        out.append("  CROSS-CHECK lidar vs encoder: %s" % (
            "WARNING - they disagree (see the lines above): check ppr / wheel radius / wheelbase, or the lidar mount values"
            if bad else ("OK - lidar and encoders agree" if (self.crosschecks or r["v_measured"]) else "no second measurement was taken")))
        return "\n".join(out)


# =====================================================================================================================
#  THE ROS NODE "v_best"  (detection only)
# =====================================================================================================================
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Point, PoseStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray

# ---- parameters (all can be changed from the launch file) --------------------------------------------------------------
DETECT_RATE_HZ = 5.0         # how many detections per second (the Pi needs about 10 ms per detection)
PRINT_EVERY_S = 1.0          # terminal line interval
MARKER_FRAME = "base_link"   # frame of the robot (origin on the wheel axle): the detection is expressed in it


class VBestNode(Node):
    def __init__(self):
        super().__init__("v_best")
        self.declare_parameter("config_file", "")                  # YAML with overrides of the constants at the top of this file
        cfg = str(self.get_parameter("config_file").value)
        if cfg:
            self.get_logger().info("config %s: %d values loaded" % (cfg, len(load_config(cfg))))
        self.declare_parameter("detect_rate_hz", DETECT_RATE_HZ)
        self.declare_parameter("print_every_s", PRINT_EVERY_S)
        self.declare_parameter("marker_frame", MARKER_FRAME)
        self._frame = str(self.get_parameter("marker_frame").value)
        self._print_every = float(self.get_parameter("print_every_s").value)
        self._scan = None
        self._nav_state = ""
        self._last_print = 0.0
        self._found_count = 0
        self._total = 0

        self.create_subscription(LaserScan, SCAN_TOPIC, self._on_scan, qos_profile_sensor_data)
        self.create_subscription(String, STATUS_TOPIC, self._on_status, 10)
        self.found_pub = self.create_publisher(Bool, "/dock/v_found", 5)
        self.pose_pub = self.create_publisher(PoseStamped, "/dock/v_pose", 5)
        self.info_pub = self.create_publisher(String, "/dock/v_info", 5)
        self.marker_pub = self.create_publisher(MarkerArray, "/dock/markers", 5)
        self.create_timer(1.0 / max(0.5, float(self.get_parameter("detect_rate_hz").value)), self._detect)
        self.get_logger().info("v_best ready: looking for a %.0f deg V, wings %.0f mm, opening %.0f mm on %s. "
                               "This node never moves the robot." % (V_INCLUDED_ANGLE_DEG, V_WING_LENGTH * 1e3,
                                                                     V_OPENING * 1e3, SCAN_TOPIC))

    # ----------------------------------------------------------------------------------------------------- callbacks
    def _on_scan(self, msg: LaserScan):
        self._scan = (list(msg.ranges), msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max)

    def _on_status(self, msg: String):
        self._nav_state = msg.data.split(" ")[0] if msg.data else ""

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------------------------------------------------ detection
    def _detect(self):
        scan = self._scan
        if scan is None:
            if self._now() - self._last_print > 3.0:
                self._last_print = self._now()
                self.get_logger().warn("no %s messages yet: is the lidar driver running?" % SCAN_TOPIC)
            return
        det = detect_v(*scan)
        self._total += 1
        self.found_pub.publish(Bool(data=det is not None))
        arr = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)

        if det is None:
            arr.markers.append(self._text("V NOT FOUND", (0.0, 0.0), ColorRGBA(r=1.0, g=0.3, b=0.3, a=1.0), 5))
            self.marker_pub.publish(arr)
            seen = "; ".join("corner %.0f deg, wings %.0f/%.0f cm at x=%.2f y=%.2f" % (a, w[0] * 100, w[1] * 100, v[0], v[1])
                             for a, w, v in LAST_SEEN[:3]) or "no V-like corner at all"
            self._print("V NOT FOUND. Wanted: %.0f deg +-%.0f, wings %.0f cm +-%.0f. Lidar saw: %s"
                        % (V_INCLUDED_ANGLE_DEG, V_ANGLE_TOL_DEG, V_WING_LENGTH * 100, PC_WING_TOL * 100, seen))
            return

        self._found_count += 1
        ax, ay = float(det["apex"][0]), float(det["apex"][1])        # ROS messages insist on plain Python floats
        ux, uy = float(det["u"][0]), float(det["u"][1])
        phi = math.atan2(uy, ux)
        he, lat, along = dock_errors(det["apex"], det["u"])

        pose = PoseStamped()
        pose.header.frame_id = self._frame
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = ax, ay
        pose.pose.orientation.z, pose.pose.orientation.w = math.sin(phi / 2.0), math.cos(phi / 2.0)
        self.pose_pub.publish(pose)

        self._add_markers(arr, ax, ay, ux, uy, phi, he, lat, along)
        self.marker_pub.publish(arr)
        info = ("V FOUND  lidar->apex along axis %.3f m | lateral %+.3f m | heading %+.1f deg | V angle %.1f deg | "
                "wings %.2f/%.2f m | rms %.0f mm | %s%s"
                % (along, lat, math.degrees(he), det["angle_deg"], det["wing_lengths"][0], det["wing_lengths"][1],
                   det["rms"] * 1e3, det.get("method", "corner"), " | plate in the lidar plane" if det.get("occluded") else ""))
        self._print(info)

    def _print(self, text):
        self.info_pub.publish(String(data=text))
        now = self._now()
        if now - self._last_print >= self._print_every:
            self._last_print = now
            self.get_logger().info(text)

    # --------------------------------------------------------------------------------------------------- RViz markers
    def _add_markers(self, arr, ax, ay, ux, uy, phi, he, lat, along):
        wings = self._base(Marker.LINE_LIST, 0, 0.012)
        wings.color = ColorRGBA(r=1.0, g=0.9, b=0.0, a=1.0)
        for d in _wing_dirs(phi):
            wings.points.append(Point(x=ax, y=ay, z=0.0))
            wings.points.append(Point(x=ax + V_WING_LENGTH * d[0], y=ay + V_WING_LENGTH * d[1], z=0.0))
        arr.markers.append(wings)

        apex = self._base(Marker.SPHERE, 1, 0.05)
        apex.scale.y = apex.scale.z = 0.05
        apex.pose.position.x, apex.pose.position.y = ax, ay
        apex.color = ColorRGBA(r=1.0, g=0.1, b=0.1, a=1.0)
        arr.markers.append(apex)

        axis = self._base(Marker.ARROW, 2, 0.015)
        axis.scale.y, axis.scale.z = 0.03, 0.04
        axis.points = [Point(x=ax, y=ay, z=0.0), Point(x=ax + 0.4 * ux, y=ay + 0.4 * uy, z=0.0)]
        axis.color = ColorRGBA(r=0.2, g=0.4, b=1.0, a=1.0)
        arr.markers.append(axis)

        # where the LIDAR must end up (all points are in the robot frame, the lidar sits LIDAR_X_IN_BASE behind the axle)
        hr = hold_range()
        goal = self._base(Marker.SPHERE, 3, 0.06)
        goal.scale.y = goal.scale.z = 0.06
        goal.pose.position.x, goal.pose.position.y = ax + hr * ux, ay + hr * uy
        goal.color = ColorRGBA(r=0.1, g=0.9, b=0.2, a=1.0)
        arr.markers.append(goal)

        txt = "lateral %+.1f cm  heading %+.1f deg  distance %.2f m (stop at %.2f)" % (lat * 100.0, math.degrees(he), along, hr)
        if self._nav_state:
            txt += "\n" + self._nav_state
        arr.markers.append(self._text(txt, (ax + 0.2 * ux, ay + 0.2 * uy + 0.15), ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0), 4))

    def _base(self, mtype, mid, size):
        m = Marker()
        m.header.frame_id = self._frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = "dock_v", mid, mtype, Marker.ADD
        m.scale.x = size
        m.pose.orientation.w = 1.0
        m.lifetime.sec, m.lifetime.nanosec = 1, 0
        return m

    def _text(self, text, xy, color, mid):
        m = self._base(Marker.TEXT_VIEW_FACING, mid, 0.06)
        m.scale.z = 0.06
        m.pose.position.x, m.pose.position.y, m.pose.position.z = xy[0], xy[1], 0.25
        m.text, m.color = text, color
        return m


def main(args=None):
    rclpy.init(args=args)
    node = VBestNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
