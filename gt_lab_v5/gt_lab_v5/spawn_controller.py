"""
Spawn Controller (v4.1)
═══════════════════════

A standalone ROS 2 node that drives robots to their YAML spawn positions
using a per-robot 3-phase state machine (pivot → drive → align yaw).

This node BYPASSES Block F entirely. It publishes /tb3_i/cmd_vel directly.
Block F must be in 'dormant' mode while this runs (the GUI coordinates).

The node is dormant on startup. The GUI triggers it via /gt_lab/spawn_trigger.
The node reports its state via /gt_lab/spawn_status (latched).

Termination:
  - Convergence: all robots within (tolerance, tolerance_yaw) for K
    consecutive iterations (default 10 at 20 Hz = 0.5 s of stability)
  - Timeout (safety net): max_duration seconds since trigger
  - Safety: any robot reports safety violation (Block G)
  - External abort: GUI publishes False to /gt_lab/spawn_trigger

The controller publishes cmd_vel only while running. When dormant
(idle or after completion), it publishes nothing — Block F (if active)
or TurtleBot's internal cmd_vel timeout handles idle behavior.
"""
import json
import math
import os
import time
from enum import Enum
from typing import Dict, Optional

import rclpy
import yaml
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                        ReliabilityPolicy)
from std_msgs.msg import Bool, String


RE = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
BE = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
LATCHED = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
)


class Phase(Enum):
    PIVOT = "pivot"        # turning in place toward target
    DRIVE = "drive"        # driving forward to target
    ALIGN = "align"        # at target, rotating to spawn yaw
    DONE = "done"          # this robot has converged


class RobotInfo:
    """Per-robot bookkeeping for the spawn controller."""
    def __init__(self, ns: str, spawn_x: float, spawn_y: float,
                 spawn_yaw: float):
        self.ns = ns
        self.spawn_x = spawn_x
        self.spawn_y = spawn_y
        self.spawn_yaw = spawn_yaw
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.seen = False
        self.phase = Phase.PIVOT


def _yaw_from_quat(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _wrap_pi(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class SpawnController(Node):

    def __init__(self):
        super().__init__("spawn_controller")

        # Parameters (from launch file, populated from spawn_controller.yaml)
        self.declare_parameter("config_path", "")
        self.declare_parameter("pos_tolerance", 0.08)
        self.declare_parameter("yaw_tolerance", 0.10)
        self.declare_parameter("k_pivot", 0.8)
        self.declare_parameter("k_v", 0.4)
        self.declare_parameter("k_w_drive", 0.5)
        self.declare_parameter("v_max", 0.22)
        self.declare_parameter("w_max", 2.84)
        self.declare_parameter("phase_switch_threshold", 0.20)
        self.declare_parameter("convergence_required_ticks", 10)
        self.declare_parameter("max_duration", 30.0)
        self.declare_parameter("control_hz", 20.0)

        cfg_path = self.get_parameter("config_path").value
        if not cfg_path:
            cfg_path = os.path.expanduser(
                "~/gt_lab_v5/config/experiment.yaml")
        self._cfg_path = cfg_path

        self._pos_tol = float(self.get_parameter("pos_tolerance").value)
        self._yaw_tol = float(self.get_parameter("yaw_tolerance").value)
        self._k_pivot = float(self.get_parameter("k_pivot").value)
        self._k_v = float(self.get_parameter("k_v").value)
        self._k_w_drive = float(self.get_parameter("k_w_drive").value)
        self._v_max = float(self.get_parameter("v_max").value)
        self._w_max = float(self.get_parameter("w_max").value)
        self._phase_switch = float(
            self.get_parameter("phase_switch_threshold").value)
        self._conv_ticks_required = int(
            self.get_parameter("convergence_required_ticks").value)
        self._max_duration = float(self.get_parameter("max_duration").value)
        self._control_hz = float(self.get_parameter("control_hz").value)

        # Load spawn positions
        self._robots: Dict[str, RobotInfo] = {}
        self._reload_spawns()

        # State
        self._running = False
        self._t_start = 0.0
        self._consecutive_converged_ticks = 0
        self._safety_violation = False

        # Subscribers — odometry per robot
        for ns in self._robots:
            self.create_subscription(
                Odometry, f"/{ns}/odometry/mixed",
                lambda msg, n=ns: self._on_odom(n, msg), RE)

        # Subscriber — safety
        self.create_subscription(
            String, "/gt_lab/safety_status", self._on_safety, RE)

        # Subscriber — trigger from GUI
        self.create_subscription(
            Bool, "/gt_lab/spawn_trigger", self._on_trigger, LATCHED)

        # Publishers — cmd_vel per robot
        self._cmd_pubs: Dict[str, any] = {
            ns: self.create_publisher(Twist, f"/{ns}/cmd_vel", RE)
            for ns in self._robots}

        # Publisher — status (latched, so late-joining GUI gets current state)
        self._status_pub = self.create_publisher(
            String, "/gt_lab/spawn_status", LATCHED)
        self._publish_status("idle", "spawn controller ready")

        # Control loop timer — runs at control_hz, but only acts when _running
        self.create_timer(1.0 / self._control_hz, self._tick)

        self.get_logger().info(
            f"[spawn_controller] ready  N={len(self._robots)}  "
            f"pos_tol={self._pos_tol}m yaw_tol={self._yaw_tol}rad  "
            f"hz={self._control_hz}")

    # ── Spawn config ───────────────────────────────────────────
    def _reload_spawns(self):
        """Re-read experiment.yaml in case it was edited between runs."""
        try:
            with open(self._cfg_path) as f:
                cfg = yaml.safe_load(f)
        except Exception as e:
            self.get_logger().error(f"can't read {self._cfg_path}: {e}")
            return
        robots_cfg = cfg.get("robots", {}) or {}
        new_robots: Dict[str, RobotInfo] = {}
        for ns, rc in robots_cfg.items():
            if isinstance(rc, dict):
                sx = float(rc.get("x", 0.0))
                sy = float(rc.get("y", 0.0))
                syaw = float(rc.get("yaw", 0.0))
            else:
                sx = sy = syaw = 0.0
            # Preserve existing pose if we already have this robot
            existing = self._robots.get(ns) if hasattr(self, "_robots") else None
            r = RobotInfo(ns, sx, sy, syaw)
            if existing is not None:
                r.x = existing.x
                r.y = existing.y
                r.theta = existing.theta
                r.seen = existing.seen
            new_robots[ns] = r
        self._robots = new_robots

    # ── Subscribers ────────────────────────────────────────────
    def _on_odom(self, ns: str, msg: Odometry):
        if ns not in self._robots:
            return
        r = self._robots[ns]
        r.x = msg.pose.pose.position.x
        r.y = msg.pose.pose.position.y
        r.theta = _yaw_from_quat(msg.pose.pose.orientation)
        r.seen = True

    def _on_safety(self, msg: String):
        try:
            data = json.loads(msg.data)
            for k, v in data.items():
                if k.startswith("_"):
                    continue
                if v != "ok":
                    self._safety_violation = True
                    return
            self._safety_violation = False
        except Exception:
            pass

    def _on_trigger(self, msg: Bool):
        if msg.data:
            if self._running:
                self.get_logger().warn(
                    "[spawn_controller] trigger received while already running")
                return
            self._start()
        else:
            if self._running:
                self._abort("external_abort")

    # ── Lifecycle ──────────────────────────────────────────────
    def _start(self):
        # Re-read config so user can edit spawn positions between runs
        self._reload_spawns()

        # Check all robots are visible
        missing = [ns for ns, r in self._robots.items() if not r.seen]
        if missing:
            self._publish_status(
                "aborted",
                f"robots not visible yet: {missing} "
                f"(EKF may not have initialized)")
            return

        # Reset state
        for r in self._robots.values():
            r.phase = Phase.PIVOT
        self._t_start = time.time()
        self._consecutive_converged_ticks = 0
        self._running = True
        self._publish_status("running", "spawn controller started")
        self.get_logger().info("[spawn_controller] START")
        # Log targets
        for ns, r in self._robots.items():
            self.get_logger().info(
                f"  {ns}: target=({r.spawn_x:.3f}, {r.spawn_y:.3f}, "
                f"{r.spawn_yaw:.3f}rad)  "
                f"current=({r.x:.3f}, {r.y:.3f}, {r.theta:.3f}rad)")

    def _complete(self, reason: str):
        self._running = False
        # Publish final zero Twist to every robot
        zero = Twist()
        for pub in self._cmd_pubs.values():
            pub.publish(zero)
        elapsed = time.time() - self._t_start
        self._publish_status(
            "complete",
            f"converged in {elapsed:.1f}s — {reason}")
        self.get_logger().info(
            f"[spawn_controller] COMPLETE: {reason} ({elapsed:.1f}s)")

    def _abort(self, reason: str):
        self._running = False
        zero = Twist()
        for pub in self._cmd_pubs.values():
            pub.publish(zero)
        elapsed = time.time() - self._t_start
        self._publish_status(
            "aborted",
            f"aborted after {elapsed:.1f}s — {reason}")
        self.get_logger().warn(
            f"[spawn_controller] ABORT: {reason} ({elapsed:.1f}s)")

    def _publish_status(self, state: str, reason: str):
        m = String()
        progress = {
            ns: {
                "phase": r.phase.value,
                "dx": r.spawn_x - r.x,
                "dy": r.spawn_y - r.y,
                "dist": math.hypot(r.spawn_x - r.x, r.spawn_y - r.y),
                "dyaw": _wrap_pi(r.spawn_yaw - r.theta),
            } for ns, r in self._robots.items()
        }
        m.data = json.dumps({
            "state": state, "reason": reason, "progress": progress,
            "ts": time.time(),
        })
        self._status_pub.publish(m)

    # ── Main control loop ─────────────────────────────────────
    def _tick(self):
        if not self._running:
            return

        # Termination checks
        if self._safety_violation:
            self._abort("safety violation")
            return

        elapsed = time.time() - self._t_start
        if elapsed > self._max_duration:
            self._abort(f"timeout ({self._max_duration}s)")
            return

        # Update each robot's phase and compute (v, w)
        all_done = True
        for ns, r in self._robots.items():
            v, w = self._compute_robot_cmd(r)
            v = max(-self._v_max, min(self._v_max, v))
            w = max(-self._w_max, min(self._w_max, w))

            cmd = Twist()
            cmd.linear.x = v
            cmd.angular.z = w
            self._cmd_pubs[ns].publish(cmd)

            if r.phase != Phase.DONE:
                all_done = False

        # Convergence ticking
        if all_done:
            self._consecutive_converged_ticks += 1
            if self._consecutive_converged_ticks >= self._conv_ticks_required:
                self._complete(
                    f"all robots stable for "
                    f"{self._conv_ticks_required} ticks")
                return
        else:
            self._consecutive_converged_ticks = 0

        # Periodic status update (every ~0.5s)
        if int(elapsed * 2) != int((elapsed - 1.0 / self._control_hz) * 2):
            self._publish_status("running", f"elapsed {elapsed:.1f}s")

    def _compute_robot_cmd(self, r: RobotInfo) -> tuple:
        """Per-robot 3-phase controller. Returns (v, omega) in robot frame."""
        dx = r.spawn_x - r.x
        dy = r.spawn_y - r.y
        distance = math.hypot(dx, dy)

        # If already at position, head to align phase
        if distance < self._pos_tol:
            if r.phase != Phase.ALIGN and r.phase != Phase.DONE:
                r.phase = Phase.ALIGN

        # Phase transitions for pivot → drive
        if r.phase == Phase.PIVOT:
            target_heading = math.atan2(dy, dx)
            heading_err = _wrap_pi(target_heading - r.theta)
            if abs(heading_err) < self._phase_switch:
                r.phase = Phase.DRIVE

        # Compute (v, w) based on phase
        if r.phase == Phase.PIVOT:
            target_heading = math.atan2(dy, dx)
            heading_err = _wrap_pi(target_heading - r.theta)
            return (0.0, self._k_pivot * heading_err)

        if r.phase == Phase.DRIVE:
            target_heading = math.atan2(dy, dx)
            heading_err = _wrap_pi(target_heading - r.theta)
            # If heading drifts too far, snap back to pivot phase
            if abs(heading_err) > self._phase_switch * 2.0:
                r.phase = Phase.PIVOT
                return (0.0, self._k_pivot * heading_err)
            v = self._k_v * distance
            w = self._k_w_drive * heading_err
            return (v, w)

        if r.phase == Phase.ALIGN:
            yaw_err = _wrap_pi(r.spawn_yaw - r.theta)
            if abs(yaw_err) < self._yaw_tol:
                r.phase = Phase.DONE
                return (0.0, 0.0)
            return (0.0, self._k_pivot * yaw_err)

        # DONE phase
        return (0.0, 0.0)


def main(args=None):
    rclpy.init(args=args)
    node = SpawnController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Best-effort: command zero velocity on the way out so robots
        # are not left running on the last nonzero cmd_vel.
        try:
            if rclpy.ok():
                [p.publish(Twist()) for p in node._cmd_pubs.values()]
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
