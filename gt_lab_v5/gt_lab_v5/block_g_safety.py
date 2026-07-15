"""
Block G — Safety Monitor
════════════════════════

INPUT:  /tb3_i/odometry/mixed (for ALL i, i=1..N)
OUTPUT: /gt_lab/safety_status (JSON per-robot status, 10 Hz)

Role-blind geometric safety:
  (a) Arena boundary — robot within arena_margin of wall → stop
  (b) Inter-robot distance — any pair closer than min_robot_dist → stop

Block F subscribes to /gt_lab/safety_status and self-enforces.
No twist_mux needed.

Reads experiment.yaml directly from filesystem for parameters.
One instance total (watches all robots).
"""
import json
import math
import os
import rclpy
import yaml
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry
from std_msgs.msg import String

RE = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)

DEFAULT_CFG = os.path.expanduser("~/gt_lab_v5/config/experiment.yaml")


class SafetyMonitor(Node):
    def __init__(self):
        super().__init__("block_g_safety")

        # Read config directly from filesystem
        cfg_path = os.environ.get("GT_LAB_CONFIG", DEFAULT_CFG)
        with open(cfg_path) as f:
            cfg = yaml.safe_load(f)

        robots = cfg.get("robots", {})
        self._N = len(robots)
        self._margin = float(cfg["safety"]["arena_margin"])
        self._min_d = float(cfg["safety"]["min_robot_dist"])
        w = float(cfg["arena"]["width"]) / 2.0
        h = float(cfg["arena"]["height"]) / 2.0
        self._x_lim = w - self._margin
        self._y_lim = h - self._margin

        self._poses = {}
        self._status = {}
        self._pub_status = self.create_publisher(
            String, "/gt_lab/safety_status", RE)

        for i in range(1, self._N + 1):
            ns = f"tb3_{i}"
            self._status[ns] = "ok"
            self.create_subscription(
                Odometry, f"/{ns}/odometry/mixed",
                lambda m, n=ns: self._cb_odom(n, m), RE)

        # 10 Hz check
        self.create_timer(0.1, self._tick)

        self.get_logger().info(
            f"[block_g] ready: N={self._N} "
            f"x_lim={self._x_lim:.2f} y_lim={self._y_lim:.2f} "
            f"min_d={self._min_d}")

    def _cb_odom(self, ns, msg: Odometry):
        self._poses[ns] = (msg.pose.pose.position.x,
                           msg.pose.pose.position.y)

    def _tick(self):
        if not self._poses:
            return

        # Reset all to ok
        for ns in self._status:
            self._status[ns] = "ok"

        violations = []

        # (a) Arena boundary
        for ns, (x, y) in list(self._poses.items()):
            if abs(x) > self._x_lim or abs(y) > self._y_lim:
                violations.append((ns, f"BOUNDARY x={x:.2f} y={y:.2f}"))
                self._status[ns] = "boundary_violation"

        # (b) Pairwise distance
        nss = list(self._poses.keys())
        for i in range(len(nss)):
            for j in range(i + 1, len(nss)):
                na, nb = nss[i], nss[j]
                xa, ya = self._poses[na]
                xb, yb = self._poses[nb]
                d = math.sqrt((xa - xb) ** 2 + (ya - yb) ** 2)
                if d < self._min_d:
                    violations.append(
                        (f"{na}&{nb}", f"TOO_CLOSE d={d:.3f}"))
                    if self._status[na] == "ok":
                        self._status[na] = "collision_risk"
                    if self._status[nb] == "ok":
                        self._status[nb] = "collision_risk"

        # Publish
        payload = dict(self._status)
        if violations:
            payload["_violations"] = violations
        m = String()
        m.data = json.dumps(payload)
        self._pub_status.publish(m)

        if violations:
            for tag, reason in violations:
                self.get_logger().warn(f"[block_g] SAFETY: {tag}: {reason}")


def main(args=None):
    rclpy.init(args=args)
    node = SafetyMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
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
