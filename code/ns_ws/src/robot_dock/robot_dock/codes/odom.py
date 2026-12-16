#!/usr/bin/env python3
"""
odom.py  --  /wheel_states  ->  /odom  and the TF odom -> base_link   (differential drive, encoders only)

    subscribes   /wheel_states   sensor_msgs/JointState   wheel angles in rad (from encoder.py)
    publishes    /odom           nav_msgs/Odometry        pose in the odom frame (x, y, yaw) and speed in the base_link frame
                 TF              odom -> base_link        (origin of base_link = the middle of the wheel axle)

Method: every message gives the wheel angle change dpl, dpr (rad). distance of each wheel = angle * WHEEL_RADIUS,
    ds = (dl + dr) / 2 * SCALE_LINEAR        dtheta = (dr - dl) / WHEELBASE * SCALE_ANGULAR
    x += ds cos(theta + dtheta/2)            y += ds sin(theta + dtheta/2)            theta += dtheta        (midpoint rule)
There is no IMU: yaw comes from the wheels only, so wheel slip and a wrong WHEELBASE show up as yaw drift.

CALIBRATION (do once, on the floor you will use)
    1. SCALE_LINEAR : drive 2.00 m straight; if /odom says 1.96 m, SCALE_LINEAR = 2.00 / 1.96.
    2. SCALE_ANGULAR: turn the robot by hand exactly 360 deg; if /odom yaw changes by 352 deg, SCALE_ANGULAR = 360 / 352.
"""

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster

# =============================================================================
#  PARAMETERS
# =============================================================================
WHEEL_RADIUS = 0.05          # m   wheels are 100 mm in diameter
WHEELBASE = 0.342            # m   wheel centre to wheel centre (measured)
SCALE_LINEAR = 1.0           # distance calibration factor (see the docstring)
SCALE_ANGULAR = 1.0          # rotation calibration factor
PUBLISH_TF = True            # False if another node (EKF) publishes odom -> base_link
ODOM_FRAME = "odom"
BASE_FRAME = "base_link"
WHEEL_STATES_TOPIC = "/wheel_states"
ODOM_TOPIC = "/odom"
MAX_GAP_S = 1.0              # a longer gap between two wheel messages is not integrated (the baseline is just reset)
LEFT_NAME = "left_wheel"
RIGHT_NAME = "right_wheel"


class OdomNode(Node):
    def __init__(self):
        super().__init__("odom")
        for name, default in (("wheel_radius", WHEEL_RADIUS), ("wheelbase", WHEELBASE), ("scale_linear", SCALE_LINEAR),
                              ("scale_angular", SCALE_ANGULAR), ("publish_tf", PUBLISH_TF)):
            self.declare_parameter(name, default)
        g = lambda n: self.get_parameter(n).value
        self._r, self._b = float(g("wheel_radius")), float(g("wheelbase"))
        self._sl, self._sa = float(g("scale_linear")), float(g("scale_angular"))
        self._tf_on = bool(g("publish_tf"))

        self.x = self.y = self.yaw = 0.0
        self._prev = None                      # (t, left angle, right angle)
        self._warned = False
        self._tf = TransformBroadcaster(self) if self._tf_on else None
        self._pub = self.create_publisher(Odometry, ODOM_TOPIC, 10)
        self.create_subscription(JointState, WHEEL_STATES_TOPIC, self._on_wheels, 10)
        self.get_logger().info("odom ready: wheel radius %.3f m, wheelbase %.3f m, scale %.3f / %.3f, TF %s"
                               % (self._r, self._b, self._sl, self._sa, "on" if self._tf_on else "off"))

    def _on_wheels(self, msg: JointState):
        try:
            il, ir = msg.name.index(LEFT_NAME), msg.name.index(RIGHT_NAME)
        except ValueError:
            il, ir = 0, 1                                      # names missing: assume [left, right]
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if t <= 0.0:
            t = self.get_clock().now().nanoseconds * 1e-9
        pl, pr = msg.position[il], msg.position[ir]
        if self._prev is None:
            self._prev = (t, pl, pr)
            return
        t0, pl0, pr0 = self._prev
        dt = t - t0
        self._prev = (t, pl, pr)
        if dt <= 0.0 or dt > MAX_GAP_S:
            return
        dl, dr = (pl - pl0) * self._r, (pr - pr0) * self._r
        ds = 0.5 * (dl + dr) * self._sl
        dth = (dr - dl) / self._b * self._sa
        self.x += ds * math.cos(self.yaw + 0.5 * dth)
        self.y += ds * math.sin(self.yaw + 0.5 * dth)
        self.yaw = math.atan2(math.sin(self.yaw + dth), math.cos(self.yaw + dth))
        self._publish(msg.header.stamp, ds / dt, dth / dt)

    def _publish(self, stamp, v, w):
        qz, qw = math.sin(self.yaw / 2.0), math.cos(self.yaw / 2.0)
        od = Odometry()
        od.header.stamp = stamp
        od.header.frame_id = ODOM_FRAME
        od.child_frame_id = BASE_FRAME
        od.pose.pose.position.x, od.pose.pose.position.y = self.x, self.y
        od.pose.pose.orientation.z, od.pose.pose.orientation.w = qz, qw
        od.twist.twist.linear.x, od.twist.twist.angular.z = v, w
        cov = [0.0] * 36
        for i, c in ((0, 1e-3), (7, 1e-3), (14, 1e6), (21, 1e6), (28, 1e6), (35, 1e-2)):
            cov[i] = c
        od.pose.covariance = cov
        tcov = [0.0] * 36
        for i, c in ((0, 1e-3), (7, 1e6), (14, 1e6), (21, 1e6), (28, 1e6), (35, 1e-2)):
            tcov[i] = c
        od.twist.covariance = tcov
        self._pub.publish(od)
        if self._tf is not None:
            tr = TransformStamped()
            tr.header.stamp = stamp
            tr.header.frame_id = ODOM_FRAME
            tr.child_frame_id = BASE_FRAME
            tr.transform.translation.x, tr.transform.translation.y = self.x, self.y
            tr.transform.rotation.z, tr.transform.rotation.w = qz, qw
            self._tf.sendTransform(tr)


def main(args=None):
    rclpy.init(args=args)
    node = OdomNode()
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
