"""
Backstepping Tracker (v4 failsafe)
═══════════════════════════════════════════════════════

Replaces Block F (feedback linearization). Tracks a virtual particle
reference trajectory published by MATLAB, using Kanayama-style backstepping
control that respects the unicycle nonholonomic constraint.

INPUT:
  /tb3_i/odometry/mixed   — real robot state (from EKF)
  /tb3_i/reference           — virtual particle reference from MATLAB
                                Float64MultiArray with 6 elements:
                                [zx, zy, zvx, zvy, ax, ay]
  /gt_lab/safety_status      — JSON — Block G's safety assessment
  /gt_lab/block_f_mode       (String, latched — "dormant" | "active")
                                Same topic name as Block F so the GUI /
                                Spawn workflow is unchanged.

OUTPUT:
  /tb3_i/cmd_vel             — Twist for the robot

Control law (Kanayama 1990):
  Errors in body frame:
    e_x   =  cos(θ)·(zx - x) + sin(θ)·(zy - y)
    e_y   = -sin(θ)·(zx - x) + cos(θ)·(zy - y)
    e_θ   = wrap_to_pi(θd - θ)
  
  Reference heading and velocities:
    vd    = sqrt(zvx² + zvy²)
    θd    = atan2(zvy, zvx)        (when vd > ε)
    ωd    = (zvx·ay - zvy·ax)/vd²  (when vd > ε)
  
  Control:
    v     = vd · cos(e_θ) + k1 · e_x
    ω     = ωd + vd · (k2 · e_y + k3 · sin(e_θ))

Tracks the reference at "now" — no spatial or temporal lookahead.
The d parameter from FB-lin is GONE. Gains k1, k2, k3 are robust
to small variations (unlike d, which was pathologically sensitive).

Three behaviors per tick (50 Hz):
  1. Safety violation → publish zero (Block G says stop)
  2. Reference watchdog → publish zero (MATLAB stopped)
  3. Normal → compute backstepping command, saturate, publish

One instance per robot.
"""
import json
import math
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import (QoSProfile, ReliabilityPolicy, DurabilityPolicy)
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String, Float64MultiArray

RE = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
BE = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
# Latched profile: mode topic. Late-joining tracker instances
# (or restarts) get the current mode immediately.
LATCHED = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL)


def _yaw_from_quat(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _wrap_pi(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class BacksteppingTracker(Node):
    def __init__(self):
        super().__init__("backstepping_tracker")
        # Parameters
        self.declare_parameter("robot_namespace", "tb3_1")
        self.declare_parameter("k1", 1.0)
        self.declare_parameter("k2", 5.0)
        self.declare_parameter("k3", 2.0)
        self.declare_parameter("v_max", 0.22)
        self.declare_parameter("w_max", 2.84)
        self.declare_parameter("watchdog_timeout", 2.0)
        self.declare_parameter("control_rate", 50.0)
        self.declare_parameter("vd_min", 1e-3)  # below this, treat as stationary

        self._ns = self.get_parameter("robot_namespace").value
        self._k1 = float(self.get_parameter("k1").value)
        self._k2 = float(self.get_parameter("k2").value)
        self._k3 = float(self.get_parameter("k3").value)
        self._v_max = float(self.get_parameter("v_max").value)
        self._w_max = float(self.get_parameter("w_max").value)
        self._watchdog_timeout = float(
            self.get_parameter("watchdog_timeout").value)
        self._control_rate = float(self.get_parameter("control_rate").value)
        self._vd_min = float(self.get_parameter("vd_min").value)

        # State
        self._x = 0.0
        self._y = 0.0
        self._theta = 0.0
        self._has_state = False
        # Reference: [zx, zy, zvx, zvy, ax, ay]
        self._ref = [0.0] * 6
        self._has_ref = False
        self._last_ref_time = 0.0
        self._safety_ok = True
        # v4: mode — "dormant" or "active". Default dormant; the GUI
        # activates after Spawn completes (publishes /gt_lab/block_f_mode).
        self._mode = "dormant"

        # Subscribers
        self.create_subscription(
            Odometry, f"/{self._ns}/odometry/mixed",
            self._cb_odom, RE)
        self.create_subscription(
            Float64MultiArray, f"/{self._ns}/reference",
            self._cb_reference, RE)
        self.create_subscription(
            String, "/gt_lab/safety_status",
            self._cb_safety, RE)
        self.create_subscription(
            String, "/gt_lab/block_f_mode",
            self._cb_mode, LATCHED)

        # Publisher
        self._pub_cmd = self.create_publisher(
            Twist, f"/{self._ns}/cmd_vel", RE)

        # Control timer (50 Hz)
        self.create_timer(1.0 / self._control_rate, self._control_tick)

        self.get_logger().info(
            f"[backstepping|{self._ns}] ready — "
            f"k1={self._k1} k2={self._k2} k3={self._k3} "
            f"v_max={self._v_max} w_max={self._w_max} "
            f"watchdog={self._watchdog_timeout}s "
            f"rate={self._control_rate}Hz "
            f"(starting mode=DORMANT — waiting for /gt_lab/block_f_mode)")

    # ── Subscribers ────────────────────────────────────────────
    def _cb_mode(self, msg: String):
        new_mode = (msg.data or "").strip().lower()
        if new_mode not in ("dormant", "active"):
            self.get_logger().warn(
                f"[backstepping|{self._ns}] unknown mode "
                f"'{new_mode}' — ignoring")
            return
        if new_mode != self._mode:
            self.get_logger().info(
                f"[backstepping|{self._ns}] mode change: "
                f"{self._mode.upper()} → {new_mode.upper()}")
            self._mode = new_mode
            if new_mode == "dormant":
                # Forget the reference — a future run starts fresh
                self._has_ref = False
                self._last_ref_time = 0.0

    def _cb_odom(self, msg: Odometry):
        self._x = msg.pose.pose.position.x
        self._y = msg.pose.pose.position.y
        self._theta = _yaw_from_quat(msg.pose.pose.orientation)
        self._has_state = True

    def _cb_reference(self, msg: Float64MultiArray):
        if len(msg.data) < 6:
            self.get_logger().warn(
                f"[backstepping|{self._ns}] reference has "
                f"{len(msg.data)} elements, expected 6")
            return
        self._ref = list(msg.data[:6])
        self._has_ref = True
        self._last_ref_time = self.get_clock().now().nanoseconds * 1e-9

    def _cb_safety(self, msg: String):
        try:
            status = json.loads(msg.data)
            robot_status = status.get(self._ns, "ok")
            was_ok = self._safety_ok
            self._safety_ok = (robot_status == "ok")
            if not self._safety_ok and was_ok:
                self.get_logger().warn(
                    f"[backstepping|{self._ns}] safety override: {robot_status}")
        except Exception:
            pass

    # ── Control tick ───────────────────────────────────────────
    def _control_tick(self):
        # 1. Safety override — fires even in dormant mode, guaranteeing
        #    Block G's veto power regardless of who's nominally in charge.
        if not self._safety_ok:
            self._pub_cmd.publish(Twist())
            return

        # 2. Dormant: Spawn Controller (or whoever) is the active
        #    publisher. Stay out of the way.
        if self._mode == "dormant":
            return

        # 3. Need both state and reference
        if not self._has_state:
            return
        if not self._has_ref:
            # Reference hasn't arrived yet — stay silent
            return

        # 4. Watchdog: if reference is stale, halt
        now = self.get_clock().now().nanoseconds * 1e-9
        if (now - self._last_ref_time) > self._watchdog_timeout:
            self._pub_cmd.publish(Twist())
            return

        # 5. Compute backstepping control
        zx, zy, zvx, zvy, ax, ay = self._ref
        x, y, theta = self._x, self._y, self._theta

        # Reference heading, speed, yaw rate
        vd = math.hypot(zvx, zvy)
        if vd < self._vd_min:
            # Reference is (near) stationary — don't fight yaw
            theta_d = theta
            omega_d = 0.0
        else:
            theta_d = math.atan2(zvy, zvx)
            omega_d = (zvx * ay - zvy * ax) / (vd * vd)

        # Errors in body frame
        dx = zx - x
        dy = zy - y
        cos_t = math.cos(theta)
        sin_t = math.sin(theta)
        e_x =  cos_t * dx + sin_t * dy
        e_y = -sin_t * dx + cos_t * dy
        e_theta = _wrap_pi(theta_d - theta)

        # Backstepping control (Kanayama 1990)
        v = vd * math.cos(e_theta) + self._k1 * e_x
        w = omega_d + vd * (self._k2 * e_y + self._k3 * math.sin(e_theta))

        # Saturate
        v = max(-self._v_max, min(self._v_max, v))
        w = max(-self._w_max, min(self._w_max, w))

        # Publish
        cmd = Twist()
        cmd.linear.x = v
        cmd.angular.z = w
        self._pub_cmd.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = BacksteppingTracker()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Best-effort: command zero velocity on the way out so robots
        # are not left running on the last nonzero cmd_vel.
        try:
            if rclpy.ok():
                node._pub_cmd.publish(Twist())
        except Exception:
            pass
        # NOTE: no explicit destroy_node(). On Humble, destroying
        # publishers during interpreter teardown can block forever
        # (publisher.destroy_when_not_in_use), especially if a second
        # SIGINT lands mid-destroy. The OS reclaims everything at
        # process exit; try_shutdown is the only cleanup needed.
        try:
            rclpy.try_shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
