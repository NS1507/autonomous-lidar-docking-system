#!/usr/bin/env python3
"""
Motor Controller Node (GPIO differential drive, Raspberry Pi)

/cmd_vel  -> per-wheel target RPM -> speed ramp -> feedforward + PI -> PWM duty
/joint_states (left_wheel_joint / right_wheel_joint) is the RPM feedback.

What is different from the first version (and why):
  * Wheel targets that exceed what the motors can do are scaled DOWN TOGETHER,
    so the left/right ratio (= the curve) is kept.  Clipping only the fast
    wheel flattens the curve (this is what happens with 'm', 'u', 'o', '.').
  * Targets are ramped (accel_rpm_per_s).  A reversal (i -> ,) passes smoothly
    through zero instead of flipping the H-bridge at full speed.
  * Missing /joint_states no longer drives the duty to 100 %: without fresh
    feedback the node runs open-loop on the feedforward only, and says so.
  * Integral limit is in DUTY % (i_limit_duty), the old ki_max was in rpm*s
    and capped the I term at only ~6 % duty.
  * cmd_vel_timeout default 1.0 s: teleop_twist_keyboard sends one message per
    key press, and key auto-repeat only starts after ~0.5 s.
  * Feedforward slope per wheel AND per direction, fitted from the on-floor log
    (the right wheel needs ~25 % more duty than the left when reversing).
  * Controlled braking: slowing down uses its own, faster ramp (decel_rpm_per_s) and,
    while the wheel is still faster than the ramp, a PROPORTIONAL brake (brake_kp,
    capped at brake_max_duty) is applied instead of just coasting.  The ramp limits
    the deceleration so the wheels do not skid; the cap limits the brake torque.
    Only when the wheel is really slow (ramp ~0) the full active brake holds it.
  * A log line every 0.5 s with direction, target, measured RPM and duty.

PINS (BCM): LEFT  DIR1=17 (DIRM1A, pin 11)  DIR2=27 (DIRM1B, pin 13)  PWM=12 (PWM1, pin 32)
            RIGHT DIR1=21 (DIRM4B, pin 40)  DIR2=20 (DIRM4A, pin 38)  PWM=19 (PWM4, pin 35)

Encoders: by default (encoder_source = gpio) this node reads the wheel encoders itself
(pins above). Stop any other program that reads the same encoder pins first.
To use /joint_states from another node instead:  --ros-args -p encoder_source:=joint_states

ODOMETRY (for SLAM / Nav2): publishes /odom (nav_msgs/Odometry) and the TF odom -> base_link
from the wheel encoders (wheel_radius, wheelbase, ppr_l/ppr_r).  The encoders count unsigned
edges, so the sign comes from the direction the node itself commanded.
    publish_odom (true), odom_frame (odom), base_frame (base_link)
Calibrate wheelbase with a 360 degree turn:  new_wheelbase = wheelbase * (turned_angle / 360).

Live tuning:
    ros2 param set /motor_controller_node kp_rpm_l 0.30
    ros2 param set /motor_controller_node ki_rpm_l 0.8
    ros2 param set /motor_controller_node wheelbase 0.30      # curve strength
    ros2 param set /motor_controller_node cmd_vel_timeout 1.0

Straighten a drift (multiplies that wheel's target RPM in that direction):
    reversing drifts to the south-east (right wheel too slow)  ->  raise trim_r_rev, e.g. 1.05
    ros2 param set /motor_controller_node trim_r_rev 1.05
    (or lower trim_l_rev, e.g. 0.95).  Same idea for trim_*_fwd.
"""

import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
try:
    from tf2_ros import TransformBroadcaster
except ImportError:                      # odometry TF is then simply not published
    TransformBroadcaster = None
import RPi.GPIO as GPIO

# ── GPIO pins (BCM) ──────────────────────────────────────────────────────────
LEFT_DIR1, LEFT_DIR2, LEFT_PWM = 17, 27, 12
RIGHT_DIR1, RIGHT_DIR2, RIGHT_PWM = 21, 20, 19

# encoder pins (BCM), used when encoder_source = gpio
LEFT_ENC_A, LEFT_ENC_B = 23, 24      # HESM1A (pin 16), HESM1B (pin 18)
RIGHT_ENC_A, RIGHT_ENC_B = 6, 26     # HESM4A (pin 31), HESM4B (pin 37)

RAD_S_TO_RPM = 60.0 / (2.0 * math.pi)


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


class WheelController:
    """Feedforward + PI on RPM, output is PWM duty in percent."""

    def __init__(self):
        self.integral = 0.0
        self.duty = 0.0

    def reset(self):
        self.integral = 0.0
        self.duty = 0.0

    def update(self, target_rpm, measured_rpm, dt, p, closed_loop, integrate=True):
        if target_rpm < 0.5:
            self.reset()
            return 0.0

        ff = p['ff_slope'] * target_rpm + p['ff_offset']

        if not closed_loop:                      # no fresh feedback: feedforward only
            self.integral = 0.0
            self.duty = clamp(ff, p['min_duty'], p['max_duty'])
            return self.duty

        error = target_rpm - measured_rpm
        # no integrating while the target is still ramping: the lag between ramp
        # and wheel is not a real error and would wind up into an overshoot
        new_i = self.integral + (error * dt if integrate else 0.0)
        if p['ki'] > 0.0:
            lim = p['i_limit'] / p['ki']         # limit the I *contribution* in duty %
            new_i = clamp(new_i, -lim, lim)

        unsat = ff + p['kp'] * error + p['ki'] * new_i
        winding_up = (unsat > p['max_duty'] and error > 0.0) or \
                     (unsat < p['min_duty'] and error < 0.0)
        if not winding_up:                       # freeze integral while saturated
            self.integral = new_i

        out = ff + p['kp'] * error + p['ki'] * self.integral
        self.duty = clamp(out, p['min_duty'], p['max_duty'])
        return self.duty


class Wheel:
    def __init__(self, name, dir1, dir2, pwm_pin, freq, enc_a=None, enc_b=None, ppr=376.0):
        self.name, self.dir1, self.dir2 = name, dir1, dir2
        GPIO.setup([dir1, dir2], GPIO.OUT)
        GPIO.setup(pwm_pin, GPIO.OUT)
        self.pwm = GPIO.PWM(pwm_pin, freq)
        self.pwm.start(0)

        self.ppr = ppr           # encoder counts per wheel revolution (A channel, both edges)
        self.count = 0
        self.last_count = 0
        if enc_a is not None:
            GPIO.setup([enc_a, enc_b], GPIO.IN, pull_up_down=GPIO.PUD_UP)
            GPIO.add_event_detect(enc_a, GPIO.BOTH, callback=self._on_edge)

        self.ctrl = WheelController()
        self.ramp = 0.0          # signed RPM currently commanded (after ramp limit)
        self.direction = 0       # -1, 0, +1 as last written to the DIR pins
        self.last_dir = 1        # last non-zero direction (the wheel keeps rolling that way while braking)
        self.measured = 0.0      # RPM magnitude from /joint_states
        self.duty = 0.0
        self.braked = False
        self.assisting = False   # proportional brake active (DIR pins both low)
        self.slowing = False     # ramp currently moving toward zero
        self.wait_since = None   # when we started waiting for the wheel to slow down

    def _on_edge(self, channel):
        self.count += 1

    def read_rpm(self, dt, alpha=0.4):
        """RPM magnitude from the encoder edges since the last call (filtered)."""
        c = self.count
        delta = c - self.last_count
        self.last_count = c
        raw = (delta / self.ppr) * (60.0 / dt)
        self.measured = alpha * raw + (1.0 - alpha) * self.measured

    def set_direction(self, d):
        GPIO.output(self.dir1, GPIO.HIGH if d > 0 else GPIO.LOW)
        GPIO.output(self.dir2, GPIO.LOW if d > 0 else GPIO.HIGH)
        self.direction = d
        if d != 0:
            self.last_dir = d

    def brake_assist(self, duty):
        """Partial brake while the wheel is faster than the ramp: both DIR low + PWM duty."""
        GPIO.output(self.dir1, GPIO.LOW)
        GPIO.output(self.dir2, GPIO.LOW)
        self.pwm.ChangeDutyCycle(duty)
        self.assisting = True
        self.braked = False
        self.duty = -duty            # negative in the log = braking

    def drive(self, duty):
        if self.assisting and self.direction != 0:
            self.set_direction(self.direction)   # give the DIR pins back
        self.assisting = False
        self.braked = False
        self.duty = duty
        self.pwm.ChangeDutyCycle(duty)

    def stop(self, active_brake):
        """Wheel is really stopped. Active brake = both DIR low + PWM 100 %."""
        if self.braked:
            return
        GPIO.output(self.dir1, GPIO.LOW)
        GPIO.output(self.dir2, GPIO.LOW)
        self.pwm.ChangeDutyCycle(100.0 if active_brake else 0.0)
        self.ctrl.reset()
        self.ramp = 0.0
        self.direction = 0
        self.duty = 0.0
        self.assisting = False
        self.braked = True

    def shutdown(self):
        GPIO.output(self.dir1, GPIO.LOW)
        GPIO.output(self.dir2, GPIO.LOW)
        self.pwm.ChangeDutyCycle(0.0)
        self.pwm.stop()


class MotorControllerNode(Node):

    def __init__(self):
        super().__init__('motor_controller_node')

        # geometry
        self.declare_parameter('wheelbase', 0.30)        # m, effective track width
        self.declare_parameter('wheel_radius', 0.05)     # m
        # LEFT wheel
        self.declare_parameter('kp_rpm_l', 0.30)
        self.declare_parameter('ki_rpm_l', 0.8)
        # feedforward = slope * RPM + offset (duty %). Slopes fitted from the on-floor log
        # (steady duty needed at ~102 RPM): right wheel needs much more duty in reverse.
        self.declare_parameter('ff_slope_l', 0.31)
        self.declare_parameter('ff_slope_l_rev', 0.31)
        self.declare_parameter('ff_offset_l', 5.0)       # duty % to start turning
        # RIGHT wheel
        self.declare_parameter('kp_rpm_r', 0.30)
        self.declare_parameter('ki_rpm_r', 0.8)
        self.declare_parameter('ff_slope_r', 0.34)
        self.declare_parameter('ff_slope_r_rev', 0.415)
        self.declare_parameter('ff_offset_r', 5.0)
        # limits and behaviour
        self.declare_parameter('i_limit_duty', 25.0)     # max duty % the I term may add
        self.declare_parameter('pwm_freq', 350)
        self.declare_parameter('max_duty', 100.0)
        self.declare_parameter('min_duty_running', 15.0)
        self.declare_parameter('max_wheel_rpm', 150.0)   # keep below the no-load ~165-175
        self.declare_parameter('accel_rpm_per_s', 150.0)   # about what the motors can really do
        # braking: decel ramp (RPM/s; 350 RPM/s = ~1.8 m/s^2 for r=0.05, well below wheel slip)
        self.declare_parameter('decel_rpm_per_s', 350.0)
        self.declare_parameter('brake_kp', 1.2)            # brake duty % per RPM the wheel is too fast
        self.declare_parameter('brake_max_duty', 60.0)     # cap on the proportional brake (<100 = no skid)
        self.declare_parameter('brake_deadband_rpm', 5.0)  # overspeed tolerated before braking
        # target multipliers per wheel and direction (1.0 = no change)
        self.declare_parameter('trim_l_fwd', 1.0)
        self.declare_parameter('trim_r_fwd', 1.0)
        self.declare_parameter('trim_l_rev', 1.0)
        self.declare_parameter('trim_r_rev', 1.0)
        self.declare_parameter('cmd_vel_timeout', 1.0)
        self.declare_parameter('feedback_timeout', 0.3)
        self.declare_parameter('reverse_wait_rpm', 20.0)  # flip direction only below this RPM
        self.declare_parameter('reverse_wait_max', 1.0)   # ...but never wait longer than this (s)
        self.declare_parameter('use_active_braking', True)
        # where the wheel RPM comes from:
        #   gpio         = read the encoders here (needs the encoder pins; stop any other node using them)
        #   joint_states = use /joint_states from another node
        self.declare_parameter('encoder_source', 'gpio')
        self.declare_parameter('ppr_l', 376.42)
        self.declare_parameter('ppr_r', 375.91)
        # odometry output
        self.declare_parameter('publish_odom', True)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('left_joint', 'left_wheel_joint')
        self.declare_parameter('right_joint', 'right_wheel_joint')

        GPIO.setmode(GPIO.BCM)
        GPIO.setwarnings(False)
        freq = self._p('pwm_freq')
        self.encoder_source = self._p('encoder_source')
        gpio_enc = (self.encoder_source == 'gpio')
        self.left = Wheel('L', LEFT_DIR1, LEFT_DIR2, LEFT_PWM, freq,
                          LEFT_ENC_A if gpio_enc else None, LEFT_ENC_B, self._p('ppr_l'))
        self.right = Wheel('R', RIGHT_DIR1, RIGHT_DIR2, RIGHT_PWM, freq,
                           RIGHT_ENC_A if gpio_enc else None, RIGHT_ENC_B, self._p('ppr_r'))

        # odometry state
        self.odom_x = self.odom_y = self.odom_th = 0.0
        self.odom_cl = self.left.count
        self.odom_cr = self.right.count
        self.odom_pub = None
        self.tf_br = None
        if self._p('publish_odom') and gpio_enc:
            self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
            if TransformBroadcaster is not None:
                self.tf_br = TransformBroadcaster(self)
            else:
                self.get_logger().warn('tf2_ros not found: /odom is published but not the TF.')

        self.cmd_active = False
        self.last_cmd_time = time.monotonic()
        self.target_linear = 0.0
        self.target_angular = 0.0
        self.last_js_time = None
        self.last_time = time.monotonic()

        self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        if not gpio_enc:
            self.create_subscription(JointState, '/joint_states', self.joint_states_callback, 10)
        self.create_timer(0.05, self.control_loop)       # 20 Hz
        self.get_logger().info('Motor controller started (ramp + FF + PI + braking).')

    # ── helpers ────────────────────────────────────────────────────────────
    def _p(self, name):
        return self.get_parameter(name).value

    def _wheel_params(self, side, P, reverse=False):
        slope = self._p(f'ff_slope_{side}_rev') if reverse else self._p(f'ff_slope_{side}')
        return {
            'kp': self._p(f'kp_rpm_{side}'), 'ki': self._p(f'ki_rpm_{side}'),
            'ff_slope': slope, 'ff_offset': self._p(f'ff_offset_{side}'),
            'i_limit': P['i_limit_duty'], 'min_duty': P['min_duty_running'],
            'max_duty': P['max_duty'],
        }

    def _update_odom(self, dt):
        circ = 2.0 * math.pi * self._p('wheel_radius')
        cl, cr = self.left.count, self.right.count
        dl = (cl - self.odom_cl) / self._p('ppr_l') * circ * self.left.last_dir
        dr = (cr - self.odom_cr) / self._p('ppr_r') * circ * self.right.last_dir
        self.odom_cl, self.odom_cr = cl, cr
        d = 0.5 * (dl + dr)
        dth = (dr - dl) / self._p('wheelbase')
        self.odom_x += d * math.cos(self.odom_th + 0.5 * dth)
        self.odom_y += d * math.sin(self.odom_th + 0.5 * dth)
        self.odom_th += dth
        qz, qw = math.sin(0.5 * self.odom_th), math.cos(0.5 * self.odom_th)
        stamp = self.get_clock().now().to_msg()
        odom_f, base_f = self._p('odom_frame'), self._p('base_frame')

        m = Odometry()
        m.header.stamp = stamp
        m.header.frame_id = odom_f
        m.child_frame_id = base_f
        m.pose.pose.position.x = self.odom_x
        m.pose.pose.position.y = self.odom_y
        m.pose.pose.orientation.z = qz
        m.pose.pose.orientation.w = qw
        m.twist.twist.linear.x = d / dt
        m.twist.twist.angular.z = dth / dt
        m.pose.covariance = [0.0] * 36
        m.twist.covariance = [0.0] * 36
        for i, v in ((0, 0.02), (7, 0.02), (14, 1e3), (21, 1e3), (28, 1e3), (35, 0.05)):
            m.pose.covariance[i] = v
            m.twist.covariance[i] = v
        self.odom_pub.publish(m)

        if self.tf_br is not None:
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = odom_f
            t.child_frame_id = base_f
            t.transform.translation.x = self.odom_x
            t.transform.translation.y = self.odom_y
            t.transform.rotation.z = qz
            t.transform.rotation.w = qw
            self.tf_br.sendTransform(t)

    # ── callbacks ──────────────────────────────────────────────────────────
    def cmd_vel_callback(self, msg):
        self.cmd_active = True
        self.last_cmd_time = time.monotonic()
        self.target_linear = msg.linear.x
        self.target_angular = msg.angular.z

    def joint_states_callback(self, msg):
        try:
            li = msg.name.index(self._p('left_joint'))
            ri = msg.name.index(self._p('right_joint'))
        except ValueError:
            return
        self.left.measured = abs(msg.velocity[li]) * RAD_S_TO_RPM
        self.right.measured = abs(msg.velocity[ri]) * RAD_S_TO_RPM
        self.last_js_time = time.monotonic()

    # ── control loop ───────────────────────────────────────────────────────
    def control_loop(self):
        now = time.monotonic()
        dt = clamp(now - self.last_time, 0.001, 0.2)
        self.last_time = now

        if self.cmd_active and (now - self.last_cmd_time) > self._p('cmd_vel_timeout'):
            if abs(self.target_linear) > 1e-3 or abs(self.target_angular) > 1e-3:
                self.get_logger().warn('cmd_vel timeout - stopping.')
            self.cmd_active = False
            self.target_linear = 0.0
            self.target_angular = 0.0

        # wheel targets (signed RPM)
        half = self._p('wheelbase') / 2.0
        k = 60.0 / (2.0 * math.pi * self._p('wheel_radius'))
        t_l = (self.target_linear - self.target_angular * half) * k
        t_r = (self.target_linear + self.target_angular * half) * k

        # per-direction trim: compensates motor / wheel / feedback differences
        # (e.g. robot drifts when reversing -> tune trim_r_rev / trim_l_rev)
        t_l *= self._p('trim_l_fwd') if t_l >= 0 else self._p('trim_l_rev')
        t_r *= self._p('trim_r_fwd') if t_r >= 0 else self._p('trim_r_rev')

        # too fast for the motors -> scale BOTH so the curve is kept
        peak = max(abs(t_l), abs(t_r))
        limit = self._p('max_wheel_rpm')
        if peak > limit:
            s = limit / peak
            t_l, t_r = t_l * s, t_r * s

        # ramp the commanded RPM toward the target
        for wheel, tgt in ((self.left, t_l), (self.right, t_r)):
            wheel.slowing = (tgt - wheel.ramp) * wheel.ramp < 0.0   # moving toward zero
            rate = self._p('decel_rpm_per_s') if wheel.slowing else self._p('accel_rpm_per_s')
            step = rate * dt
            wheel.ramp += clamp(tgt - wheel.ramp, -step, step)

        P = {n: self._p(n) for n in ('i_limit_duty', 'min_duty_running', 'max_duty',
                                     'use_active_braking', 'feedback_timeout',
                                     'reverse_wait_rpm', 'reverse_wait_max',
                                     'brake_kp', 'brake_max_duty', 'brake_deadband_rpm')}
        if self.encoder_source == 'gpio':
            self.left.read_rpm(dt)
            self.right.read_rpm(dt)
            fb_ok = True
        else:
            fb_ok = (self.last_js_time is not None and
                     (now - self.last_js_time) < P['feedback_timeout'])

        for wheel, side, tgt in ((self.left, 'l', t_l), (self.right, 'r', t_r)):
            if abs(wheel.ramp) < 0.5:
                if abs(tgt) < 0.5:
                    wheel.stop(P['use_active_braking'])    # really stopped
                else:
                    wheel.ctrl.reset()                      # passing through zero
                    wheel.drive(0.0)
                continue
            d = 1 if wheel.ramp > 0 else -1
            if d != wheel.direction:
                # Never flip the H-bridge while the wheel is still spinning:
                # hold the brake until it is slow (or reverse_wait_max passes).
                if wheel.wait_since is None:
                    wheel.wait_since = now
                if (fb_ok and wheel.measured > P['reverse_wait_rpm'] and
                        (now - wheel.wait_since) < P['reverse_wait_max']):
                    wheel.stop(P['use_active_braking'])
                    wheel.ramp = 0.0
                    continue
                wheel.wait_since = None
                wheel.ctrl.reset()
                wheel.set_direction(d)
            else:
                wheel.wait_since = None
            over = wheel.measured - abs(wheel.ramp)
            if fb_ok and wheel.slowing and over > P['brake_deadband_rpm']:
                # wheel is still faster than the decel ramp -> brake in proportion, capped
                wheel.ctrl.reset()
                wheel.brake_assist(clamp(P['brake_kp'] * (over - P['brake_deadband_rpm']),
                                         0.0, P['brake_max_duty']))
                continue
            ramp_done = abs(wheel.ramp - tgt) < 2.0
            duty = wheel.ctrl.update(abs(wheel.ramp), wheel.measured, dt,
                                     self._wheel_params(side, P, d < 0), fb_ok, ramp_done)
            wheel.drive(duty)

        if self.odom_pub is not None:
            self._update_odom(dt)

        moving = (abs(self.left.ramp) > 0.5 or abs(self.right.ramp) > 0.5)
        if moving:
            self.get_logger().info(
                f"cmd v={self.target_linear:+.2f} w={self.target_angular:+.2f} | "
                f"L dir {self.left.direction:+d} tgt {self.left.ramp:+6.1f} "
                f"meas {self.left.measured:6.1f} duty {self.left.duty:5.1f} | "
                f"R dir {self.right.direction:+d} tgt {self.right.ramp:+6.1f} "
                f"meas {self.right.measured:6.1f} duty {self.right.duty:5.1f} | "
                f"fb {self.encoder_source if fb_ok else 'MISSING (open-loop)'}",
                throttle_duration_sec=0.5)

    def destroy_node(self):
        self.left.shutdown()
        self.right.shutdown()
        GPIO.cleanup()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MotorControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()