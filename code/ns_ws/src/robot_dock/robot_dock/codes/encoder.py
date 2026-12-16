#!/usr/bin/env python3
"""
encoder.py  --  wheel encoder counting on the Raspberry Pi  ->  /wheel_states

Reads the two hall-effect wheel encoders (quadrature A/B, directly on the Pi's GPIO pins) and publishes
    /wheel_states   sensor_msgs/JointState   name = [left_wheel, right_wheel]
                                             position = wheel angle in rad (counts up when the robot drives FORWARD)
                                             velocity = wheel speed in rad/s (filtered)
odom.py turns that into /odom.

Section A is already filled in with the pins and counts of YOUR motor_controller (left A = BCM 23, right A = BCM 6, 376.42 / 375.91 counts
per wheel revolution). Check them before the first run.
IMPORTANT: motor_controller.py claims the SAME pins and publishes /odom itself. Never run it together with this node (the second one
fails with 'Failed to add edge detection'). Use this node on its own for encoder tests, or instead of motor_controller's odometry.
Pins are BCM (GPIO) numbers, not board pin numbers. Raspberry Pi pins are 3.3 V ONLY: a 5 V hall encoder needs a level
shifter or a voltage divider on its A and B outputs.

HOW TO CHECK THE WIRING (nothing needs to move by motor)
    ros2 run robot_dock encoder
    ros2 topic echo /wheel_states --field position
    Turn the LEFT wheel forward by hand: position[0] must increase (if it decreases: INVERT_LEFT = True).
    Turn the RIGHT wheel forward by hand: position[1] must increase (if it decreases: INVERT_RIGHT = True).
    Turn a wheel exactly one revolution: its position must grow by 6.283 (if not: TICKS_PER_WHEEL_REV is wrong).
The node also prints the raw counts every DEBUG_PRINT_EVERY_S seconds and warns when the robot is commanded to move
but a wheel counts nothing.

BACKEND = "sim" counts fake ticks from /cmd_vel (with the motor dead-band), so the whole chain can be tested without hardware.
"""

import math
import threading

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState

# =============================================================================
#  PARAMETERS
# =============================================================================
# ---- A. SET THESE (hardware) ----------------------------------------------------------------------------------------
BACKEND = "gpio"             # "gpio" = real encoders on the Pi, "sim" = fake encoders driven by /cmd_vel
LEFT_A_PIN = 23              # BCM pin of the left encoder channel A   (your motor_controller: HESM1A, board pin 16)
LEFT_B_PIN = -1              # -1 = use channel A only, exactly like your motor_controller (both edges of A, direction from /cmd_vel)
RIGHT_A_PIN = 6              # BCM pin of the right encoder channel A  (your motor_controller: HESM4A, board pin 31)
RIGHT_B_PIN = -1             # -1 = channel A only
TICKS_PER_WHEEL_REV = 376.2  # default counts per wheel revolution (both edges of channel A); the two wheels are set separately below
TICKS_LEFT = 376.42          # your calibrated ppr_l
TICKS_RIGHT = 375.91         # your calibrated ppr_r
INVERT_LEFT = False          # True if the left wheel position goes DOWN when the robot drives forward
INVERT_RIGHT = False         # same for the right wheel (the two motors are mirrored, so one of them usually needs True)
PULL = "up"                  # internal pull resistor on the encoder pins: "up", "down" or "none"

# ---- B. robot (used for the sim backend and the stuck-encoder check) --------------------------------------------------
WHEEL_RADIUS = 0.05          # m   wheels are 100 mm in diameter
WHEELBASE = 0.342            # m   wheel centre to wheel centre

# ---- C. publishing ----------------------------------------------------------------------------------------------------
WHEEL_STATES_TOPIC = "/wheel_states"
CMD_VEL_TOPIC = "/cmd_vel"
PUBLISH_RATE_HZ = 50.0
VELOCITY_FILTER = 0.5        # 0..1, share of the NEW speed in the filtered speed (1 = no filtering)
DEBUG_PRINT_EVERY_S = 5.0
STUCK_CHECK_S = 2.0          # warn if a wheel counts nothing for this long while the robot is commanded to move
STUCK_MIN_CMD = 0.08         # m/s wheel speed that counts as "commanded to move" for that check

# ---- D. sim backend (the same dead-band you measured on the real motors) ----------------------------------------------
SIM_DEADBAND = 0.19          # m/s wheel speed commands below this do not move the wheel
SIM_TAU = 0.10               # s   first-order motor lag
SIM_TICKS_PER_REV = 1000.0   # used when TICKS_PER_WHEEL_REV is not set


# =============================================================================
#  QUADRATURE DECODING  (pure functions, tested without hardware)
# =============================================================================
# state = (A << 1) | B ; the table maps (old_state << 2 | new_state) to a step of +1 (forward) or -1 (reverse).
# Forward sequence: 00 -> 01 -> 11 -> 10 -> 00.  Impossible jumps (a missed edge) give 0.
_QUAD_STEP = {0b0001: +1, 0b0111: +1, 0b1110: +1, 0b1000: +1,
              0b0010: -1, 0b1011: -1, 0b1101: -1, 0b0100: -1}


def quad_delta(old_state, new_state):
    return _QUAD_STEP.get((old_state << 2) | new_state, 0)


class GpioQuadrature:
    """One encoder on two (or one) GPIO pins, counted from edge interrupts."""

    def __init__(self, gpio, pin_a, pin_b, invert, direction_fn=None, pull="up"):
        self._gpio, self._a, self._b = gpio, pin_a, pin_b
        self._sign = -1 if invert else 1
        self._direction_fn = direction_fn
        self._lock = threading.Lock()
        self._ticks = 0
        pud = {"up": gpio.PUD_UP, "down": gpio.PUD_DOWN, "none": gpio.PUD_OFF}[pull]
        for p in (pin_a, pin_b):
            if p is not None and p >= 0:
                gpio.setup(p, gpio.IN, pull_up_down=pud)
        self._has_b = pin_b is not None and pin_b >= 0
        self._state = (gpio.input(pin_a) << 1) | (gpio.input(pin_b) if self._has_b else 0)
        gpio.add_event_detect(pin_a, gpio.BOTH, callback=self._edge)
        if self._has_b:
            gpio.add_event_detect(pin_b, gpio.BOTH, callback=self._edge)

    def _edge(self, channel):
        a = self._gpio.input(self._a)
        b = self._gpio.input(self._b) if self._has_b else 0
        new = (a << 1) | b
        if self._has_b:
            step = quad_delta(self._state, new)
        else:                                          # single channel: count rising edges, direction from the command
            step = (1 if self._direction_fn() >= 0 else -1) if channel == self._a else 0     # every edge of A, like motor_controller
        self._state = new
        if step:
            with self._lock:
                self._ticks += step * self._sign

    @property
    def ticks(self):
        with self._lock:
            return self._ticks


class SimEncoder:
    """Fake encoder: integrates a wheel speed (m/s) into ticks, with the motor dead-band and lag."""

    def __init__(self, tpr):
        self.ticks_f = 0.0
        self._v = 0.0
        self._tpr = tpr

    def step(self, v_cmd, dt):
        target = 0.0 if abs(v_cmd) < SIM_DEADBAND else v_cmd
        self._v += (target - self._v) * min(1.0, dt / SIM_TAU)
        self.ticks_f += self._v / (2.0 * math.pi * WHEEL_RADIUS) * self._tpr * dt

    @property
    def ticks(self):
        return int(self.ticks_f)


# =============================================================================
#  NODE
# =============================================================================
class EncoderNode(Node):
    def __init__(self):
        super().__init__("encoder")
        for name, default in (("backend", BACKEND), ("left_a_pin", LEFT_A_PIN), ("left_b_pin", LEFT_B_PIN),
                              ("right_a_pin", RIGHT_A_PIN), ("right_b_pin", RIGHT_B_PIN),
                              ("ticks_per_wheel_rev", TICKS_PER_WHEEL_REV), ("invert_left", INVERT_LEFT),
                              ("invert_right", INVERT_RIGHT), ("pull", PULL), ("publish_rate_hz", PUBLISH_RATE_HZ)):
            self.declare_parameter(name, default)
        p = lambda n: self.get_parameter(n).value
        self._backend = str(p("backend"))
        self._tpr = float(p("ticks_per_wheel_rev"))
        self._tpr_l, self._tpr_r = TICKS_LEFT, TICKS_RIGHT
        pins = [int(p("left_a_pin")), int(p("left_b_pin")), int(p("right_a_pin")), int(p("right_b_pin"))]

        if self._backend == "gpio":
            missing = []
            if pins[0] < 0 or pins[2] < 0:
                missing.append("left_a_pin / right_a_pin")
            if self._tpr <= 0.0:
                missing.append("ticks_per_wheel_rev")
            if missing:
                self.get_logger().fatal("not set: %s. Fill in section A at the top of encoder.py (or pass them as launch "
                                        "parameters). Refusing to start with guessed values." % ", ".join(missing))
                raise RuntimeError("encoder: " + ", ".join(missing) + " not set")
        elif self._backend == "sim":
            if self._tpr <= 0.0:
                self._tpr = SIM_TICKS_PER_REV
        else:
            raise RuntimeError("encoder: backend must be 'gpio' or 'sim', not %r" % self._backend)

        self._cmd = (0.0, 0.0)                         # last /cmd_vel (v, w)
        self.create_subscription(Twist, CMD_VEL_TOPIC, self._on_cmd, 10)
        self._pub = self.create_publisher(JointState, WHEEL_STATES_TOPIC, 10)

        if self._backend == "gpio":
            try:
                import RPi.GPIO as GPIO                # imported here so the sim backend and the tests need no Pi
            except ImportError:
                self.get_logger().fatal("RPi.GPIO is not installed: sudo apt install python3-rpi.gpio   (or pip3 install RPi.GPIO); "
                                        "your user must be in the 'gpio' group")
                raise
            GPIO.setmode(GPIO.BCM)
            self._gpio = GPIO
            self._left = GpioQuadrature(GPIO, pins[0], pins[1] if pins[1] >= 0 else None, bool(p("invert_left")),
                                        lambda: self._wheel_cmd()[0], str(p("pull")))
            self._right = GpioQuadrature(GPIO, pins[2], pins[3] if pins[3] >= 0 else None, bool(p("invert_right")),
                                         lambda: self._wheel_cmd()[1], str(p("pull")))
        else:
            self._gpio = None
            self._left, self._right = SimEncoder(self._tpr), SimEncoder(self._tpr)

        self._t_last = self._now()
        self._last_pos = (0.0, 0.0)
        self._vel = [0.0, 0.0]
        self._last_ticks = (0, 0)
        self._still_since = None
        self._last_debug = self._t_last
        self._last_warn = 0.0
        rate = float(p("publish_rate_hz"))
        self.create_timer(1.0 / rate, self._tick)
        self.get_logger().info("encoder ready (backend %s, %.1f counts per wheel revolution, wheel states on %s)"
                               % (self._backend, self._tpr, WHEEL_STATES_TOPIC))

    # ------------------------------------------------------------------------------------------------------ helpers
    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_cmd(self, msg: Twist):
        self._cmd = (msg.linear.x, msg.angular.z)

    def _wheel_cmd(self):
        v, w = self._cmd
        return v - w * WHEELBASE / 2.0, v + w * WHEELBASE / 2.0      # left, right wheel speed (m/s)

    # ------------------------------------------------------------------------------------------------------ publishing
    def _tick(self):
        now = self._now()
        dt = now - self._t_last
        if dt <= 0.0:
            return
        if self._backend == "sim":
            vl, vr = self._wheel_cmd()
            self._left.step(vl, dt)
            self._right.step(vr, dt)
        self._t_last = now
        tl, tr = self._left.ticks, self._right.ticks
        pos = (2.0 * math.pi * tl / (self._tpr_l if self._backend == "gpio" else self._tpr),
               2.0 * math.pi * tr / (self._tpr_r if self._backend == "gpio" else self._tpr))
        for i in (0, 1):
            raw = (pos[i] - self._last_pos[i]) / dt
            self._vel[i] += VELOCITY_FILTER * (raw - self._vel[i])
        self._last_pos = pos

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ["left_wheel", "right_wheel"]
        msg.position = [pos[0], pos[1]]
        msg.velocity = [self._vel[0], self._vel[1]]
        self._pub.publish(msg)
        self._diagnostics(now, tl, tr)

    def _diagnostics(self, now, tl, tr):
        if now - self._last_debug >= DEBUG_PRINT_EVERY_S:
            self._last_debug = now
            self.get_logger().info("counts: left %d  right %d  | wheel angle: left %.2f rad  right %.2f rad"
                                   % (tl, tr, self._last_pos[0], self._last_pos[1]))
        # commanded to move but a wheel counts nothing -> wiring / pin / pull-up problem
        wl, wr = self._wheel_cmd()
        moving = abs(wl) > STUCK_MIN_CMD or abs(wr) > STUCK_MIN_CMD
        changed = (tl != self._last_ticks[0]) or (tr != self._last_ticks[1])
        self._last_ticks = (tl, tr)
        if not moving or changed:
            self._still_since = None
            return
        if self._still_since is None:
            self._still_since = now
        elif now - self._still_since > STUCK_CHECK_S and now - self._last_warn > 5.0:
            self._last_warn = now
            self.get_logger().warn("the robot is commanded to move but NO encoder counts arrive: check the encoder wiring, "
                                   "the BCM pin numbers and the pull-ups (or the motors are not running)")

    def shutdown(self):
        if self._gpio is not None:
            self._gpio.cleanup()


def main(args=None):
    rclpy.init(args=args)
    node = EncoderNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
