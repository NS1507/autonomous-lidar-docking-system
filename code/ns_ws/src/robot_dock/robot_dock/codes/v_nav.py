#!/usr/bin/env python3
"""
v_nav.py  --  ROS 2 wrapper around v_best.DockingController  (the DOCKING run)
=======================================================================

Runs unchanged on
    * the real robot   (Raspberry Pi, Ubuntu 22.04, ROS 2 Humble)
    * Gazebo Harmonic  (laptop, Ubuntu 24.04, ROS 2 Jazzy, via ros_gz_bridge)
because it only uses standard topics.

    subscribes   /scan         sensor_msgs/LaserScan      (RPLidar or Gazebo gpu_lidar)
                 /odom         nav_msgs/Odometry          (wheel odometry / EKF - must be continuous)
                 /dock/start   std_msgs/Bool              True = begin docking
                 /dock/estop   std_msgs/Bool              True = stop NOW and abort the run
                 /dock/step    std_msgs/Bool              True = continue (only when STEP_MODE is on)
                 /dock/contact std_msgs/Bool              optional, only if CONTACT_TOPIC is set
    publishes    /cmd_vel      geometry_msgs/Twist        to your motor controller
                 /dock/status  std_msgs/String            state + last V measurement, 2 Hz
                 /dock/docked  std_msgs/Bool              latched; True once seated

All tunable numbers live at the top of v_best.py - there is nothing to tune here.

SEEING THE V IN RVIZ : the v_best node (dock.launch.py starts it too); this node publishes no markers.

REAL-ROBOT TEST LADDER (do them in this order)
    0.  ros2 launch robot_dock v_check.launch.py       live V reading while you push the robot by hand (motors off)
    1.  dry_run:=true                               robot never moves; prints errors and the plan it would execute
    2.  step_mode:=true, wheels lifted              watch every phase; publish /dock/step to allow the next one
    3.  step_mode:=true, robot on the floor         same, with the robot driving
    4.  default launch (stops at the staging point), then final_push:=true for the push into the dock
    At any time:  ros2 topic pub --once /dock/estop std_msgs/msg/Bool "{data: true}"

Start a docking run:
    ros2 topic pub --once /dock/start std_msgs/msg/Bool "{data: true}"
"""

import csv
import math
import os
import time

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String

from robot_dock.codes import v_best as dc

# phases in which the robot MOVES: STEP_MODE pauses before each of them
MOVING_STATES = (dc.DockingController.SEARCH_TURN, dc.DockingController.TURN_TO_STAGE,
                 dc.DockingController.DRIVE_TO_STAGE, dc.DockingController.TURN_TO_DOCK,
                 dc.DockingController.FINAL_APPROACH)


class DockingNode(Node):
    def __init__(self):
        super().__init__("v_nav")
        # launch-file parameters override the defaults at the top of v_best.py
        self.declare_parameter("config_file", "")                  # YAML with overrides of the constants at the top of v_best.py
        cfg = str(self.get_parameter("config_file").value)
        if cfg:
            self.get_logger().info("config %s: %d values loaded" % (cfg, len(dc.load_config(cfg))))
        self.declare_parameter("auto_start", dc.AUTO_START)       # start docking by itself (no /dock/start needed)
        self.declare_parameter("start_delay_s", 5.0)               # wait this long after the node is up before starting
        self.declare_parameter("dry_run", dc.DRY_RUN)
        self.declare_parameter("step_mode", dc.STEP_MODE)
        dc.AUTO_START = bool(self.get_parameter("auto_start").value)
        dc.DRY_RUN = bool(self.get_parameter("dry_run").value)
        dc.STEP_MODE = bool(self.get_parameter("step_mode").value)
        self.declare_parameter("final_push", False)               # False: stop at the staging point; True: push into the dock
        dc.STANDOFF_ONLY = not bool(self.get_parameter("final_push").value)
        self._last_wait_warn = 0.0
        self._start_delay = float(self.get_parameter("start_delay_s").value)
        self._t_up = self.get_clock().now().nanoseconds * 1e-9
        self.ctrl = dc.DockingController()

        self._scan = None            # newest scan, handed to the controller once
        self._odom = None            # (x, y, yaw, v, w)
        self._odom_t = 0.0           # node-clock time of the last odom message
        self._contact = False
        self._last_state = dc.DockingController.IDLE
        self._auto_started = False
        self._paused = False         # STEP_MODE: waiting for /dock/step
        self._log_file = None
        self._log_writer = None

        # I/O ------------------------------------------------------------------
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        # sensor-data QoS (best effort) is compatible with both reliable and best-effort publishers
        # Two callback groups (the node is run by a MultiThreadedExecutor, see main()):
        #   sensors : /scan and /odom callbacks may run WHILE the control tick is computing, so the odom time stamp used by the
        #             watchdog is always fresh (a slow tick can no longer make fresh odometry look stale)
        #   control : the tick, start / e-stop / step callbacks and the status timer run one at a time (no races on the controller)
        sensors, control = ReentrantCallbackGroup(), MutuallyExclusiveCallbackGroup()
        self.create_subscription(LaserScan, dc.SCAN_TOPIC, self._on_scan, qos_profile_sensor_data, callback_group=sensors)
        self.create_subscription(Odometry, dc.ODOM_TOPIC, self._on_odom, qos_profile_sensor_data, callback_group=sensors)
        self.create_subscription(Bool, dc.START_TOPIC, self._on_start, 10, callback_group=control)
        self.create_subscription(Bool, dc.ESTOP_TOPIC, self._on_estop, 10, callback_group=control)
        self.create_subscription(Bool, dc.STEP_TOPIC, self._on_step, 10, callback_group=control)
        if dc.CONTACT_TOPIC:
            self.create_subscription(Bool, dc.CONTACT_TOPIC, self._on_contact, 10, callback_group=control)
        self.cmd_pub = self.create_publisher(Twist, dc.CMD_VEL_TOPIC, 10)
        self.status_pub = self.create_publisher(String, dc.STATUS_TOPIC, 10)
        self.docked_pub = self.create_publisher(Bool, dc.DOCKED_TOPIC, latched)
        self.docked_pub.publish(Bool(data=False))

        self.create_timer(1.0 / dc.CONTROL_RATE_HZ, self._tick, callback_group=control)
        self.create_timer(0.5, self._publish_status, callback_group=control)
        mode = "DRY RUN (robot will not move)" if dc.DRY_RUN else ("STEP MODE" if dc.STEP_MODE else "AUTOMATIC")
        if dc.AUTO_START:
            self.get_logger().info("v_nav ready, mode: %s. Docking starts by itself %.1f s after %s and %s are both arriving."
                                   % (mode, self._start_delay, dc.SCAN_TOPIC, dc.ODOM_TOPIC))
        else:
            self.get_logger().info("v_nav ready, mode: %s. Start: ros2 topic pub --once %s std_msgs/msg/Bool '{data: true}'"
                                   % (mode, dc.START_TOPIC))

    # ----------------------------------------------------------------- callbacks
    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_scan(self, msg: LaserScan):
        self._scan = (list(msg.ranges), msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max)

    def _on_odom(self, msg: Odometry):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self._odom = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw,
                      msg.twist.twist.linear.x, msg.twist.twist.angular.z)
        self._odom_t = self._now()

    def _on_contact(self, msg: Bool):
        self._contact = msg.data

    def _on_start(self, msg: Bool):
        if not msg.data:
            return
        if self._odom is None:
            self.get_logger().warn("start ignored: no /odom received yet")
            return
        self.get_logger().info("docking started")
        self.docked_pub.publish(Bool(data=False))
        self._paused = False
        self._open_log()
        self.ctrl.start(self._now())
        self._last_state = dc.DockingController.IDLE

    def _on_estop(self, msg: Bool):
        if msg.data:
            self.get_logger().error("E-STOP received")
            self.ctrl.abort("e-stop")
            for _ in range(3):
                self.cmd_pub.publish(Twist())

    def _on_step(self, msg: Bool):
        if msg.data and self._paused:
            self.get_logger().info("step: continuing")
            self._paused = False

    # ----------------------------------------------------------------- control loop
    def _tick(self):
        now = self._now()
        if dc.AUTO_START and not self._auto_started and (self._odom is None or self._scan is None) \
                and now - self._last_wait_warn > 3.0:
            self._last_wait_warn = now
            self.get_logger().warn("waiting to start: %s | %s  (topic names: dc.SCAN_TOPIC / dc.ODOM_TOPIC at the top of v_best.py)"
                                   % ("/scan OK" if self._scan is not None else "NO %s messages yet" % dc.SCAN_TOPIC,
                                      "/odom OK" if self._odom is not None else "NO %s messages yet" % dc.ODOM_TOPIC))
        if self._odom is None:
            return
        if dc.AUTO_START and not self._auto_started and self._scan is not None and now - self._t_up >= self._start_delay:
            self._auto_started = True
            self.get_logger().info("DOCKING STARTED (AUTO START)")
            self._open_log()
            self.ctrl.start(now)

        active = self.ctrl.state not in (dc.DockingController.IDLE, dc.DockingController.DONE,
                                         dc.DockingController.FAIL)
        # watchdog: never keep driving on stale odometry
        if active and now - self._odom_t > dc.SENSOR_TIMEOUT_S:
            self.ctrl.abort("odom older than %.1f s" % dc.SENSOR_TIMEOUT_S)

        if active and now - getattr(self, "_last_progress", 0.0) >= 1.0:
            self._last_progress = now
            self.get_logger().info(self.ctrl.progress_text(self._odom, now))

        # STEP_MODE: hold still until /dock/step arrives
        if self._paused and self.ctrl.state in MOVING_STATES:
            self.cmd_pub.publish(Twist())
            return

        scan, self._scan = self._scan, None          # hand each scan over exactly once
        v, w, _ = self.ctrl.update(now, scan, self._odom, self._contact)
        v = dc.clip(v, -dc.MAX_LINEAR, dc.MAX_LINEAR)
        w = dc.clip(w, -dc.MAX_ANGULAR, dc.MAX_ANGULAR)

        # state change handling
        changed = self.ctrl.state != self._last_state
        self._last_state_prev = self._last_state
        if changed:
            self.get_logger().info("PHASE: %s" % self.ctrl.phase_text() if self.ctrl.state in dc.DockingController.PHASE_TEXT
                                   else "STATE: %s" % self.ctrl.state)
            if self.ctrl.trim_note and self.ctrl.state == dc.DockingController.ACQUIRE and self._last_state == dc.DockingController.SEATED:
                self.get_logger().warn(self.ctrl.trim_note)
            if dc.STEP_MODE and self.ctrl.state in MOVING_STATES:
                self._paused = True
                v = w = 0.0
                self.get_logger().warn("STEP MODE: next phase is %s. Publish to continue:  ros2 topic pub --once %s "
                                       "std_msgs/msg/Bool '{data: true}'" % (self.ctrl.state, dc.STEP_TOPIC))
            self._last_state = self.ctrl.state

        if dc.DRY_RUN:
            v = w = 0.0                              # belt and braces: a dry run must never move the robot

        # publish only while a run is active (and once on the tick it ends), so we never fight Nav2 for /cmd_vel
        if self.ctrl.state not in (dc.DockingController.IDLE, dc.DockingController.DONE,
                                   dc.DockingController.FAIL) or changed:
            cmd = Twist()
            cmd.linear.x, cmd.angular.z = float(v), float(w)
            self.cmd_pub.publish(cmd)
            self._log_row(now, v, w)

        if changed and self._last_state_prev == dc.DockingController.ACQUIRE and self.ctrl.plan_info and not dc.DRY_RUN:
            self.get_logger().info("PLAN: " + self.ctrl.plan_info)
        if changed and self.ctrl.state in (dc.DockingController.DONE, dc.DockingController.FAIL):
            self.cmd_pub.publish(Twist())
            for line in self.ctrl.report_text().splitlines():
                self.get_logger().info(line)
            for line in self.ctrl.banner_lines():
                (self.get_logger().error if self.ctrl.state == dc.DockingController.FAIL else self.get_logger().info)(line)
                print(line, flush=True)
            ok = self.ctrl.state == dc.DockingController.DONE and not dc.DRY_RUN
            self.docked_pub.publish(Bool(data=ok))
            self._close_log()

    def _publish_status(self):
        txt = self.ctrl._status()
        if self._paused:
            txt += " | PAUSED (step mode)"
        self.status_pub.publish(String(data=txt))

    # ----------------------------------------------------------------- CSV log
    def _open_log(self):
        self._close_log()
        if not dc.LOG_DIR:
            return
        try:
            d = os.path.expanduser(dc.LOG_DIR)
            os.makedirs(d, exist_ok=True)
            path = os.path.join(d, time.strftime("dock_%Y%m%d_%H%M%S.csv"))
            self._log_file = open(path, "w", newline="")
            self._log_writer = csv.writer(self._log_file)
            self._log_writer.writerow(["t", "state", "odom_x", "odom_y", "odom_yaw", "odom_v", "odom_w",
                                       "cmd_v", "cmd_w", "meas_lateral_m", "meas_heading_deg", "meas_along_m"])
            self.get_logger().info("logging to %s" % path)
        except OSError as e:
            self.get_logger().warn("cannot write log: %s" % e)
            self._log_file = self._log_writer = None

    def _log_row(self, t, v, w):
        if self._log_writer is None:
            return
        m = self.ctrl.last_measure
        x, y, yaw, ov, ow = self._odom
        self._log_writer.writerow(["%.3f" % t, self.ctrl.state, "%.4f" % x, "%.4f" % y, "%.4f" % yaw, "%.3f" % ov,
                                   "%.3f" % ow, "%.3f" % v, "%.3f" % w,
                                   "" if m is None else "%.4f" % m["lateral"],
                                   "" if m is None else "%.2f" % math.degrees(m["heading_err"]),
                                   "" if m is None else "%.4f" % m["along"]])

    def _close_log(self):
        if self._log_file is not None:
            self._log_file.close()
        self._log_file = self._log_writer = None

    def stop_robot(self):
        self.cmd_pub.publish(Twist())
        self._close_log()


def main(args=None):
    rclpy.init(args=args)
    node = DockingNode()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_robot()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
