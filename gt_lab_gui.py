#!/usr/bin/env python3
"""
GT Lab v5 — GUI Orchestrator
═════════════════════════════

Single-file PyQt6 application that orchestrates GT Lab experiments:

  - Reads experiment.yaml
  - Subscribes to /tb3_i/odometry/mixed (live arena view)
  - Subscribes to /gt_lab/safety_status (status indicator)
  - Subscribes to /gt_lab/experiment_done (knows when MATLAB finishes)
  - Calls Gazebo /reset_world before launching MATLAB
  - Launches MATLAB as subprocess (visible by default for debugging)
  - Publishes /gt_lab/command for E-Stop (operator interrupt)
  - Publishes zero Twist to /tb3_i/cmd_vel (immediate halt)
  - Toggles gzclient subprocess (3D Gazebo view on demand)

Usage:
    pip3 install PyQt6
    python3 gt_lab_gui.py                    # default
    python3 gt_lab_gui.py --headless         # MATLAB runs without desktop
    python3 gt_lab_gui.py --size 1024x768    # override window size
    python3 gt_lab_gui.py --no-launch-matlab # GUI only, no experiments
    python3 gt_lab_gui.py --config ~/path/to/experiment.yaml

Architecture: this file does NOT modify any ROS topic contracts.
The GUI subscribes to topics that already exist (Block C, Block G output)
and publishes to topics that already exist (cmd_vel, command).
Every block from v2 runs unchanged.
"""

import argparse
import json
import math
import os
import shutil
import signal
import subprocess
import sys
import threading
import time
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import yaml

# ── PyQt6 ──────────────────────────────────────────────────────
try:
    from PyQt6.QtCore import (QObject, QPointF, QRectF, QSize, Qt, QTimer,
                               pyqtSignal)
    from PyQt6.QtGui import (QBrush, QColor, QFont, QPainter, QPen,
                              QPolygonF)
    from PyQt6.QtWidgets import (QApplication, QComboBox, QFrame, QHBoxLayout,
                                  QLabel, QMainWindow, QMessageBox,
                                  QPushButton, QSplitter, QTextEdit,
                                  QVBoxLayout, QWidget)
except ImportError:
    print("ERROR: PyQt6 not installed.")
    print("Install with: pip3 install PyQt6")
    sys.exit(1)

# ── rclpy ──────────────────────────────────────────────────────
try:
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import (QoSProfile, ReliabilityPolicy, DurabilityPolicy,
                            HistoryPolicy)
    from std_msgs.msg import String, Bool
except ImportError:
    print("ERROR: rclpy not available.")
    print("Source ROS 2 Humble: source /opt/ros/humble/setup.bash")
    sys.exit(1)


# ════════════════════════════════════════════════════════════════
# ROS bridge — runs in a background thread, communicates with Qt
# via signals
# ════════════════════════════════════════════════════════════════

RE = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)

# Transient-local profile for the dispatcher run command.
# When a late-joining dispatcher subscribes, it receives the cached
# last command. Solves the race where GUI publishes before dispatcher
# is fully up.
RUN_QOS = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
)

# v4.1 — Latched profile for status/mode topics that should be visible
# to late-joining subscribers (spawn_status, block_f_mode, spawn_trigger).
LATCHED = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
)


@dataclass
class RobotState:
    namespace: str
    role: str
    color: str
    x: float = 0.0
    y: float = 0.0
    theta: float = 0.0
    # Spawn position from YAML — used to authoritatively reset the
    # arena view's belief of the robot's location after a teleport,
    # before any (potentially stale) /odometry/mixed messages arrive.
    spawn_x: float = 0.0
    spawn_y: float = 0.0
    spawn_yaw: float = 0.0
    trail: List[Tuple[float, float]] = field(default_factory=list)
    seen: bool = False
    # When set > 0, the next N pose updates are ignored for trail
    # accumulation (used to skip residual stale data after teleport).
    ignore_pose_updates: int = 0


class RosBridge(Node):
    """Background ROS node that bridges to the Qt main thread via signals."""

    def __init__(self, robot_namespaces: List[str], qt_signals):
        super().__init__("gt_lab_gui_bridge")
        self._signals = qt_signals
        self._robots = robot_namespaces

        # Subscribers
        for ns in robot_namespaces:
            self.create_subscription(
                Odometry, f"/{ns}/odometry/mixed",
                lambda msg, n=ns: self._cb_odom(n, msg), RE)
            # Belt-and-suspenders e-stop: GUI directly publishes zero Twist
            # alongside the /gt_lab/command publish.

        self._cmd_pubs = {
            ns: self.create_publisher(Twist, f"/{ns}/cmd_vel", RE)
            for ns in robot_namespaces}

        self.create_subscription(
            String, "/gt_lab/safety_status", self._cb_safety, RE)
        self.create_subscription(
            String, "/gt_lab/experiment_done", self._cb_done, RE)

        # v4.1 — Spawn status from spawn_controller. Latched so we
        # always have the current state, even if GUI started late.
        self.create_subscription(
            String, "/gt_lab/spawn_status", self._cb_spawn_status, LATCHED)

        # Publisher: operator commands (e-stop)
        self._command_pub = self.create_publisher(
            String, "/gt_lab/command", RE)

        # Publisher: dispatcher commands (run, exit)
        # TRANSIENT_LOCAL durability so a late-joining dispatcher
        # (still booting MATLAB) receives the last command when it subscribes.
        self._matlab_run_pub = self.create_publisher(
            String, "/gt_lab/matlab_run", RUN_QOS)

        # v4.1 — Spawn trigger to spawn_controller (latched). Bool: True
        # to start, False to abort.
        self._spawn_trigger_pub = self.create_publisher(
            Bool, "/gt_lab/spawn_trigger", LATCHED)

        # v4.1 — Block F mode (dormant | active). Latched so newly-launched
        # Block F nodes immediately know the current mode.
        self._block_f_mode_pub = self.create_publisher(
            String, "/gt_lab/block_f_mode", LATCHED)

    def _cb_odom(self, ns, msg: Odometry):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        theta = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                           1.0 - 2.0 * (q.y ** 2 + q.z ** 2))
        self._signals.pose_updated.emit(ns, x, y, theta)

    def _cb_safety(self, msg: String):
        try:
            data = json.loads(msg.data)
            self._signals.safety_changed.emit(json.dumps(data))
        except Exception:
            pass

    def _cb_done(self, msg: String):
        self._signals.experiment_done.emit(msg.data)

    def _cb_spawn_status(self, msg: String):
        self._signals.spawn_status_changed.emit(msg.data)

    def publish_estop(self):
        m = String()
        m.data = json.dumps({"op": "emergency_stop",
                              "ts": time.time()})
        self._command_pub.publish(m)
        # Belt-and-suspenders: zero cmd_vel directly
        zero = Twist()
        for pub in self._cmd_pubs.values():
            pub.publish(zero)

    def publish_matlab_run(self, payload: dict):
        m = String()
        m.data = json.dumps(payload)
        self._matlab_run_pub.publish(m)

    def publish_spawn_trigger(self, start: bool):
        """True to start the spawn controller; False to abort it."""
        m = Bool()
        m.data = bool(start)
        self._spawn_trigger_pub.publish(m)

    def publish_block_f_mode(self, mode: str):
        """Set Block F to 'dormant' or 'active' across all robots."""
        m = String()
        m.data = mode
        self._block_f_mode_pub.publish(m)

    def publish_zero_cmd_vel_to_all(self):
        """Immediate halt — publish zero Twist to every robot's cmd_vel."""
        zero = Twist()
        for pub in self._cmd_pubs.values():
            pub.publish(zero)


class RosThread(threading.Thread):
    """Spins the ROS executor in a daemon thread."""

    def __init__(self, robot_namespaces, qt_signals):
        super().__init__(daemon=True)
        self._namespaces = robot_namespaces
        self._signals = qt_signals
        self.bridge: Optional[RosBridge] = None
        self._executor: Optional[SingleThreadedExecutor] = None
        self._ready = threading.Event()

    def run(self):
        rclpy.init(args=None)
        self.bridge = RosBridge(self._namespaces, self._signals)
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self.bridge)
        self._ready.set()
        try:
            self._executor.spin()
        except Exception:
            pass

    def shutdown(self):
        if self._executor:
            self._executor.shutdown()
        if self.bridge:
            self.bridge.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass

    def wait_ready(self, timeout=5.0):
        return self._ready.wait(timeout=timeout)


# ════════════════════════════════════════════════════════════════
# Qt signals — bridge ROS thread to Qt main thread
# ════════════════════════════════════════════════════════════════

class GuiSignals(QObject):
    pose_updated = pyqtSignal(str, float, float, float)
    safety_changed = pyqtSignal(str)  # JSON string
    experiment_done = pyqtSignal(str)
    spawn_status_changed = pyqtSignal(str)  # JSON string from spawn_controller


# ════════════════════════════════════════════════════════════════
# Arena view — custom widget that paints robots and trails
# ════════════════════════════════════════════════════════════════

# Robot color palette (consistent with MATLAB plotting in v2)
ROBOT_COLORS = [
    "#E24B4A", "#378ADD", "#1D9E75", "#BA7517",
    "#8E24AA", "#00ACC1", "#D81B60", "#6D4C41",
]

COL_BG = "#FAFAF9"
COL_GRID = "#E5E4E2"
COL_WALL = "#5C5C5C"
COL_TEXT = "#3D3D3D"
COL_TEXT_DIM = "#8C8C8C"

COL_GREEN = "#1D9E75"
COL_RED = "#E24B4A"
COL_AMBER = "#BA7517"


class ArenaView(QWidget):
    """Top-down 2D arena view. Paints robots, trails, walls, grid."""

    MAX_TRAIL_POINTS = 500

    def __init__(self, arena_w: float, arena_h: float, robots: Dict[str, "RobotState"]):
        super().__init__()
        self._W = arena_w
        self._H = arena_h
        self._robots = robots
        self.setMinimumSize(QSize(300, 300))

    def world_to_screen(self, x: float, y: float) -> QPointF:
        """Map (x_world, y_world) ∈ [-W/2, +W/2] × [-H/2, +H/2] to screen pixels."""
        rect = self.rect()
        margin = 30
        avail_w = rect.width() - 2 * margin
        avail_h = rect.height() - 2 * margin
        # Maintain aspect ratio
        scale = min(avail_w / self._W, avail_h / self._H)
        cx = rect.width() / 2
        cy = rect.height() / 2
        # Note: Qt y-axis is flipped (down is positive)
        sx = cx + x * scale
        sy = cy - y * scale
        return QPointF(sx, sy)

    def world_to_scale(self) -> float:
        rect = self.rect()
        margin = 30
        avail_w = rect.width() - 2 * margin
        avail_h = rect.height() - 2 * margin
        return min(avail_w / self._W, avail_h / self._H)

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)

        # Background
        painter.fillRect(self.rect(), QColor(COL_BG))

        scale = self.world_to_scale()

        # Grid lines every 1m
        grid_pen = QPen(QColor(COL_GRID))
        grid_pen.setWidthF(0.5)
        grid_pen.setStyle(Qt.PenStyle.DashLine)
        painter.setPen(grid_pen)

        x = -math.floor(self._W / 2)
        while x <= math.ceil(self._W / 2):
            p1 = self.world_to_screen(x, -self._H / 2)
            p2 = self.world_to_screen(x, self._H / 2)
            painter.drawLine(p1, p2)
            x += 1
        y = -math.floor(self._H / 2)
        while y <= math.ceil(self._H / 2):
            p1 = self.world_to_screen(-self._W / 2, y)
            p2 = self.world_to_screen(self._W / 2, y)
            painter.drawLine(p1, p2)
            y += 1

        # Arena walls
        wall_pen = QPen(QColor(COL_WALL))
        wall_pen.setWidthF(2.0)
        painter.setPen(wall_pen)
        tl = self.world_to_screen(-self._W / 2, self._H / 2)
        br = self.world_to_screen(self._W / 2, -self._H / 2)
        painter.drawRect(QRectF(tl, br))

        # Origin marker
        org = self.world_to_screen(0, 0)
        painter.setPen(QPen(QColor(COL_TEXT_DIM), 0.5))
        painter.drawLine(QPointF(org.x() - 4, org.y()), QPointF(org.x() + 4, org.y()))
        painter.drawLine(QPointF(org.x(), org.y() - 4), QPointF(org.x(), org.y() + 4))

        # Axis labels (corners)
        painter.setPen(QPen(QColor(COL_TEXT_DIM)))
        painter.setFont(QFont("Arial", 8))
        for (xv, yv, anchor) in [
                (-self._W / 2, self._H / 2, "tl"),
                (self._W / 2, self._H / 2, "tr"),
                (-self._W / 2, -self._H / 2, "bl"),
                (self._W / 2, -self._H / 2, "br")]:
            p = self.world_to_screen(xv, yv)
            label = f"({xv:+.1f},{yv:+.1f})"
            dx = -50 if anchor[1] == "r" else 4
            dy = -4 if anchor[0] == "b" else 12
            painter.drawText(QPointF(p.x() + dx, p.y() + dy), label)

        # Robots and trails
        for ns, robot in self._robots.items():
            if not robot.seen:
                continue
            color = QColor(robot.color)

            # Trail
            if len(robot.trail) > 1:
                trail_pen = QPen(color)
                trail_pen.setWidthF(1.5)
                trail_pen.setCapStyle(Qt.PenCapStyle.RoundCap)
                painter.setPen(trail_pen)
                color_dim = QColor(color)
                color_dim.setAlphaF(0.6)
                painter.setPen(QPen(color_dim, 1.5))
                points = [self.world_to_screen(p[0], p[1])
                          for p in robot.trail]
                for i in range(len(points) - 1):
                    painter.drawLine(points[i], points[i + 1])

            # Robot dot
            p = self.world_to_screen(robot.x, robot.y)
            painter.setPen(QPen(QColor("white"), 2))
            painter.setBrush(QBrush(color))
            r = 7
            painter.drawEllipse(p, r, r)

            # Heading indicator
            heading_pen = QPen(QColor("white"), 1.5)
            painter.setPen(heading_pen)
            hx = p.x() + r * math.cos(robot.theta)
            hy = p.y() - r * math.sin(robot.theta)  # y-flip
            painter.drawLine(p, QPointF(hx, hy))

            # Label
            painter.setPen(QPen(color))
            painter.setFont(QFont("Arial", 9, QFont.Weight.Bold))
            label = f"{ns}"
            if robot.role and robot.role != "neutral":
                label += f" ({robot.role})"
            painter.drawText(QPointF(p.x() + 12, p.y() - 8), label)

        painter.end()


# ════════════════════════════════════════════════════════════════
# Main window
# ════════════════════════════════════════════════════════════════

class MainWindow(QMainWindow):
    def __init__(self, args):
        super().__init__()
        self._args = args

        # Load config
        self._config_path = self._resolve_config(args.config)
        try:
            with open(self._config_path) as f:
                self._cfg = yaml.safe_load(f)
        except Exception as e:
            QMessageBox.critical(None, "Config error",
                f"Failed to read {self._config_path}:\n{e}")
            sys.exit(1)

        # Parse robots
        robots_cfg = self._cfg.get("robots", {})
        if not robots_cfg:
            QMessageBox.critical(None, "Config error",
                "No robots defined in experiment.yaml")
            sys.exit(1)

        self._robots: Dict[str, RobotState] = {}
        for i, (ns, rc) in enumerate(robots_cfg.items()):
            color = ROBOT_COLORS[i % len(ROBOT_COLORS)]
            if isinstance(rc, dict):
                role = rc.get("role", "neutral")
                x0 = float(rc.get("x", 0.0))
                y0 = float(rc.get("y", 0.0))
                yaw0 = float(rc.get("yaw", 0.0))
            else:
                role = str(rc)
                x0 = y0 = yaw0 = 0.0
            self._robots[ns] = RobotState(
                namespace=ns, role=role, color=color,
                x=x0, y=y0, theta=yaw0,
                spawn_x=x0, spawn_y=y0, spawn_yaw=yaw0)

        self._N = len(self._robots)
        self._W = float(self._cfg["arena"]["width"])
        self._H = float(self._cfg["arena"]["height"])

        # Window size
        gui_cfg = self._cfg.get("gui", {})
        if args.size:
            try:
                w, h = args.size.lower().split("x")
                win_w, win_h = int(w), int(h)
            except Exception:
                QMessageBox.warning(None, "Bad --size",
                    f"Could not parse '{args.size}'. Using default.")
                win_w, win_h = 800, 600
        else:
            sz = gui_cfg.get("window_size", [800, 600])
            win_w, win_h = int(sz[0]), int(sz[1])

        # MATLAB mode
        self._matlab_mode = (
            "headless" if args.headless
            else gui_cfg.get("matlab_mode", "visible"))

        # Find MATLAB binary
        self._matlab_bin = self._find_matlab(gui_cfg.get("matlab_bin", "auto"))

        # v4.1: Block F mode tracking. Block F starts dormant; flips to
        # active after Spawn completes. Start button is disabled until then.
        self._block_f_active = False
        # v4.1: Spawn controller state, updated from /gt_lab/spawn_status
        self._spawn_state = "idle"  # 'idle' | 'running' | 'complete' | 'aborted'

        # Discover available algorithms from config/algorithms/*.yaml
        # (No built-ins to exclude in v4.1 — rendezvous is now a separate
        # ROS node, not an algorithm.)
        algo_dir = self._config_path.parent / "algorithms"
        self._available_algos = sorted([
            p.stem for p in algo_dir.glob("*.yaml")])
        if not self._available_algos:
            self._available_algos = ["cooperative_consensus"]
        # Initial selection: experiment.yaml's `algorithm:` field if it
        # exists in the available list; otherwise first available.
        default_algo = self._cfg.get("algorithm", "")
        if default_algo not in self._available_algos:
            default_algo = self._available_algos[0]
        self._selected_algo = default_algo

        # Window setup
        self.setWindowTitle("GT Lab v5")
        self.resize(win_w, win_h)

        # Signals (must exist before ROS thread starts)
        self._signals = GuiSignals()
        self._signals.pose_updated.connect(self._on_pose)
        self._signals.safety_changed.connect(self._on_safety)
        self._signals.experiment_done.connect(self._on_experiment_done)
        self._signals.spawn_status_changed.connect(self._on_spawn_status)

        # State
        self._safety_state = "ok"  # 'ok' | 'warn' | 'violation'
        self._safety_reason = ""
        self._ekf_state = "waiting"  # 'waiting' | 'ready'
        self._t_start: Optional[float] = None
        self._matlab_proc: Optional[subprocess.Popen] = None
        self._bag_proc: Optional[subprocess.Popen] = None
        self._results_dir: Optional[Path] = None
        self._experiment_active = False
        # _drawing_trails is True only when we want trails to accumulate.
        # Decoupled from _experiment_active so we can suppress trails
        # during the teleport-and-settle window at experiment start.
        self._drawing_trails = False

        # Build UI
        self._build_ui()

        # Start ROS bridge
        self._ros_thread = RosThread(list(self._robots.keys()), self._signals)
        self._ros_thread.start()
        self._ros_thread.wait_ready(timeout=5.0)

        # Repaint timer (smooth animation)
        self._paint_timer = QTimer(self)
        self._paint_timer.timeout.connect(self._tick)
        self._paint_timer.start(100)  # 10 Hz

        self._log("GT Lab v5 GUI ready")
        self._log(f"Config: {self._config_path}")
        self._log(f"Algorithm: {self._selected_algo} "
                  f"({len(self._available_algos)} available)")
        self._log(f"N={self._N}  arena={self._W}x{self._H}m")
        self._log(f"MATLAB: {self._matlab_mode} "
                  f"({self._matlab_bin or 'NOT FOUND'})")
        self._log("Workflow: place robots → Spawn → Start")
        self._log("(Block F dormant until first Spawn completes)")

    # ── UI construction ─────────────────────────────────────────
    def _build_ui(self):
        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(0)

        # ── Status bar ───────────────────────────────────────────
        status_bar = QFrame()
        status_bar.setStyleSheet(
            f"QFrame {{ background: #FFFFFF; "
            f"border-bottom: 1px solid #E5E4E2; }}")
        status_bar.setFixedHeight(32)
        sb = QHBoxLayout(status_bar)
        sb.setContentsMargins(12, 0, 12, 0)
        sb.setSpacing(16)

        self._lbl_title = QLabel("● GT Lab v5")
        self._lbl_title.setStyleSheet(
            f"color: {COL_TEXT}; font-weight: 500; font-size: 12px;")
        sb.addWidget(self._lbl_title)

        sb.addStretch()

        self._lbl_ekf = QLabel()
        self._lbl_ekf.setStyleSheet(f"font-size: 11px; color: {COL_TEXT};")
        sb.addWidget(self._lbl_ekf)

        self._lbl_safety = QLabel()
        self._lbl_safety.setStyleSheet(f"font-size: 11px; color: {COL_TEXT};")
        sb.addWidget(self._lbl_safety)

        self._lbl_n = QLabel(f"N={self._N}")
        self._lbl_n.setStyleSheet(f"font-size: 11px; color: {COL_TEXT_DIM};")
        sb.addWidget(self._lbl_n)

        self._lbl_time = QLabel("t=0.0s")
        self._lbl_time.setStyleSheet(
            f"font-size: 11px; color: {COL_TEXT}; font-weight: 500;")
        self._lbl_time.setMinimumWidth(70)
        sb.addWidget(self._lbl_time)

        root.addWidget(status_bar)

        # ── Main: arena (left) + event log (right) ───────────────
        splitter = QSplitter(Qt.Orientation.Horizontal)
        splitter.setHandleWidth(1)

        # Arena
        self._arena = ArenaView(self._W, self._H, self._robots)
        splitter.addWidget(self._arena)

        # Event log
        log_panel = QFrame()
        log_panel.setStyleSheet(
            "QFrame { background: #FFFFFF; "
            "border-left: 1px solid #E5E4E2; }")
        lp = QVBoxLayout(log_panel)
        lp.setContentsMargins(10, 10, 10, 10)
        lp.setSpacing(6)
        log_title = QLabel("Events")
        log_title.setStyleSheet(
            f"color: {COL_TEXT_DIM}; font-size: 11px; font-weight: 500;")
        lp.addWidget(log_title)
        self._log_widget = QTextEdit()
        self._log_widget.setReadOnly(True)
        self._log_widget.setStyleSheet(
            "QTextEdit { background: #FFFFFF; border: none; "
            "color: #3D3D3D; font-family: 'Courier New', monospace; "
            "font-size: 10px; }")
        lp.addWidget(self._log_widget)
        splitter.addWidget(log_panel)

        # 75/25 split
        splitter.setStretchFactor(0, 3)
        splitter.setStretchFactor(1, 1)
        splitter.setSizes([self.width() * 3 // 4, self.width() // 4])
        root.addWidget(splitter, stretch=1)

        # ── Control bar ──────────────────────────────────────────
        control_bar = QFrame()
        control_bar.setStyleSheet(
            "QFrame { background: #F5F5F4; "
            "border-top: 1px solid #E5E4E2; }")
        control_bar.setFixedHeight(48)
        cb = QHBoxLayout(control_bar)
        cb.setContentsMargins(12, 8, 12, 8)
        cb.setSpacing(8)

        # Algorithm label + dropdown (left side)
        algo_label = QLabel("Algorithm:")
        algo_label.setStyleSheet(
            f"color: {COL_TEXT_DIM}; font-size: 11px;")
        cb.addWidget(algo_label)

        self._algo_combo = QComboBox()
        self._algo_combo.addItems(self._available_algos)
        idx = self._available_algos.index(self._selected_algo)
        self._algo_combo.setCurrentIndex(idx)
        self._algo_combo.currentTextChanged.connect(self._on_algo_changed)
        self._algo_combo.setStyleSheet(f"""
            QComboBox {{
                background: white;
                color: {COL_TEXT};
                border: 1px solid #C8C7C2;
                border-radius: 4px;
                padding: 4px 8px;
                font-size: 11px;
                min-width: 180px;
            }}
            QComboBox:disabled {{ color: #B0B0AC; background: #EEEDEA; }}
            QComboBox::drop-down {{ border: none; width: 18px; }}
        """)
        cb.addWidget(self._algo_combo)

        cb.addStretch()

        # Spawn button — drives robots to YAML spawn positions
        # Uses spawn_controller (separate ROS node, NOT MATLAB, NOT Block F)
        self._btn_spawn = self._make_button(
            "⊕  Spawn", primary=True, color=COL_AMBER)
        self._btn_spawn.clicked.connect(self._on_spawn)
        cb.addWidget(self._btn_spawn)

        self._btn_start = self._make_button(
            "▶  Start", primary=True, color=COL_GREEN)
        self._btn_start.clicked.connect(self._on_start)
        # Disabled until Block F is active (i.e., until at least one
        # successful Spawn). Enforces the operational sequence:
        # Spawn → Start.
        self._btn_start.setEnabled(False)
        cb.addWidget(self._btn_start)

        self._btn_estop = self._make_button(
            "⏹  E-Stop", primary=True, color=COL_RED)
        self._btn_estop.clicked.connect(self._on_estop)
        # E-Stop always enabled (you can always press it)
        self._btn_estop.setEnabled(True)
        cb.addWidget(self._btn_estop)

        root.addWidget(control_bar)

        self._refresh_status()

    def _make_button(self, text: str, primary: bool = False,
                      color: str = "") -> QPushButton:
        btn = QPushButton(text)
        if primary and color:
            btn.setStyleSheet(f"""
                QPushButton {{
                    background: {color};
                    color: white;
                    border: none;
                    border-radius: 4px;
                    padding: 6px 16px;
                    font-size: 11px;
                    font-weight: 500;
                }}
                QPushButton:hover {{ background: {color}; opacity: 0.9; }}
                QPushButton:disabled {{
                    background: #D0D0CE;
                    color: #8C8C8C;
                }}
            """)
        else:
            btn.setStyleSheet(f"""
                QPushButton {{
                    background: transparent;
                    color: {COL_TEXT};
                    border: 1px solid #C8C7C2;
                    border-radius: 4px;
                    padding: 6px 12px;
                    font-size: 11px;
                }}
                QPushButton:hover {{ background: #F0EFEC; }}
                QPushButton:disabled {{ color: #B0B0AC; }}
            """)
        btn.setMinimumHeight(28)
        return btn

    # ── Event handlers ──────────────────────────────────────────
    def _on_pose(self, ns: str, x: float, y: float, theta: float):
        if ns not in self._robots:
            return
        r = self._robots[ns]
        if not r.seen:
            r.seen = True
            self._ekf_state = "ready"
            self._refresh_status()

        # Skip the first few pose updates after a reset — they may
        # carry stale data from the EKF's pre-teleport state.
        if r.ignore_pose_updates > 0:
            r.ignore_pose_updates -= 1
            # Update displayed position so the dot moves to the real
            # spot, but DO NOT append to trail.
            r.x = x
            r.y = y
            r.theta = theta
            return

        r.x = x
        r.y = y
        r.theta = theta
        # Accumulate trail only when explicitly drawing.
        if self._drawing_trails:
            r.trail.append((x, y))
            if len(r.trail) > ArenaView.MAX_TRAIL_POINTS:
                r.trail = r.trail[-ArenaView.MAX_TRAIL_POINTS:]

    def _on_safety(self, payload: str):
        try:
            data = json.loads(payload)
        except Exception:
            return
        violations = []
        for ns, status in data.items():
            if ns.startswith("_"):
                continue  # skip _violations metadata
            if status != "ok":
                violations.append((ns, status))

        # Update internal state always (so status indicator stays accurate)
        new_state = "violation" if violations else "ok"
        state_changed = (new_state != self._safety_state)
        self._safety_state = new_state
        self._safety_reason = (", ".join(f"{n}:{s}" for n, s in violations)
                                if violations else "")

        # Only log state changes while an experiment is active.
        # Otherwise Block G's idle 10 Hz publishing spams the event log.
        if state_changed and self._experiment_active:
            if violations:
                self._log(f"●  safety: {self._safety_reason}", color=COL_RED)
            else:
                self._log("safety: cleared", color=COL_GREEN)

        self._refresh_status()

    def _on_experiment_done(self, payload: str):
        self._log(f"●  experiment done: {payload}", color=COL_GREEN)
        self._cleanup_after_experiment()

    def _on_algo_changed(self, text: str):
        """User picked a different algorithm in the dropdown."""
        if text and text != self._selected_algo:
            self._selected_algo = text
            self._log(f"algorithm: {text}")

    def _do_reset(self) -> bool:
        """v4.1: no-op stub. v4 used /reset_world (Gazebo) and EKF teleport.
        v4.1 uses the Spawn Controller instead. This method is kept only
        for any callers that might still reference it. Returns True
        immediately without action.
        """
        return True

    # ── Spawn button — drives robots to YAML spawn positions ──────
    def _on_spawn(self):
        """Trigger the spawn_controller node. It will drive robots to
        their YAML spawn positions via a direct cmd_vel chain (NOT through
        Block F). Block F stays dormant.
        """
        if self._experiment_active:
            self._log("can't Spawn while experiment is active",
                      color=COL_AMBER)
            return
        if self._spawn_state == "running":
            self._log("spawn already in progress", color=COL_AMBER)
            return

        # Disable controls until spawn finishes
        self._btn_spawn.setEnabled(False)
        self._btn_start.setEnabled(False)
        self._algo_combo.setEnabled(False)

        # Make sure Block F is dormant during spawn (defense in depth —
        # it should already be dormant on first launch)
        if self._ros_thread.bridge:
            self._ros_thread.bridge.publish_block_f_mode("dormant")
            self._block_f_active = False

        # Clear trails (visual state) — fresh start
        self._drawing_trails = False
        for r in self._robots.values():
            r.trail.clear()
        self._arena.update()

        # Fire the trigger. Spawn controller will respond via /gt_lab/spawn_status.
        self._log("●  Spawn triggered", color=COL_AMBER)
        if self._ros_thread.bridge:
            self._ros_thread.bridge.publish_spawn_trigger(True)
        else:
            self._log("ERROR: ROS bridge not ready", color=COL_RED)
            self._btn_spawn.setEnabled(True)
            self._algo_combo.setEnabled(True)

    def _on_spawn_status(self, payload: str):
        """Receive status from spawn_controller via /gt_lab/spawn_status."""
        try:
            data = json.loads(payload)
        except Exception:
            return
        state = data.get("state", "")
        reason = data.get("reason", "")
        if state == self._spawn_state and state in ("idle", "running"):
            # Avoid log spam for periodic 'running' status updates
            return
        self._spawn_state = state

        if state == "running":
            self._log("spawn controller running...")
        elif state == "complete":
            self._log(f"●  spawn complete: {reason}", color=COL_GREEN)
            # Activate Block F now that robots are at spawn
            if self._ros_thread.bridge:
                self._ros_thread.bridge.publish_block_f_mode("active")
                self._block_f_active = True
            self._log("Block F activated — ready for Start")
            # Re-enable buttons
            self._btn_spawn.setEnabled(True)
            self._btn_start.setEnabled(True)
            self._algo_combo.setEnabled(True)
        elif state == "aborted":
            self._log(f"●  spawn aborted: {reason}", color=COL_RED)
            # Block F stays dormant; Start remains disabled
            self._btn_spawn.setEnabled(True)
            self._btn_start.setEnabled(False)
            self._algo_combo.setEnabled(True)

    def _on_start(self):
        if self._experiment_active:
            return
        if not self._block_f_active:
            self._log("can't Start: press Spawn first (Block F dormant)",
                      color=COL_AMBER)
            return

        if self._args.no_launch_matlab:
            self._log("--no-launch-matlab: GUI-only mode, ignoring Start")
            return

        if not self._matlab_bin:
            QMessageBox.critical(self, "MATLAB not found",
                "Set MATLAB_BIN env var or 'gui.matlab_bin' in experiment.yaml")
            return

        # Disable controls IMMEDIATELY — prevents double-click.
        self._btn_start.setEnabled(False)
        self._btn_spawn.setEnabled(False)
        self._algo_combo.setEnabled(False)

        algo = self._selected_algo
        self._log(f"●  starting experiment: {algo}", color=COL_GREEN)

        # Start bag recording (if enabled in YAML)
        if self._cfg.get("recording", {}).get("record_bag", False):
            ts = datetime.now().strftime("%Y%m%d_%H%M%S")
            self._results_dir = (
                Path.home() / "gt_lab_v5" / "results"
                / f"{algo}_{ts}_gui")
            self._results_dir.mkdir(parents=True, exist_ok=True)
            bag_path = str(self._results_dir / "bag")
            try:
                self._bag_proc = subprocess.Popen(
                    ["ros2", "bag", "record", "-o", bag_path,
                     "--regex", "/(tb3_|gt_lab).*"],
                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                self._log(f"recording → {bag_path}")
            except Exception as e:
                self._log(f"warning: bag recording failed: {e}",
                          color=COL_AMBER)

        # Launch MATLAB+dispatcher ONCE, or reuse existing
        matlab_alive = (self._matlab_proc is not None
                        and self._matlab_proc.poll() is None)
        if not matlab_alive:
            matlab_cmd = ("cd ~/gt_lab_v5/matlab; startup_ros2; "
                          "gt_lab_dispatcher")
            if self._matlab_mode == "headless":
                args = [self._matlab_bin, "-batch", matlab_cmd]
                self._log("launching MATLAB dispatcher (headless)")
            else:
                args = [self._matlab_bin, "-r", matlab_cmd]
                self._log("launching MATLAB dispatcher (visible)")

            env = os.environ.copy()
            domain = env.get("ROS_DOMAIN_ID", "0")
            env["ROS_DOMAIN_ID"] = domain
            self._log(f"  ROS_DOMAIN_ID = {domain}")

            try:
                self._matlab_proc = subprocess.Popen(args, env=env)
            except Exception as e:
                self._log(f"ERROR: failed to launch MATLAB: {e}",
                          color=COL_RED)
                self._btn_start.setEnabled(True)
                self._btn_spawn.setEnabled(True)
                self._algo_combo.setEnabled(True)
                return

            # Wait for the dispatcher to subscribe to /gt_lab/matlab_run.
            # Subscription-count polling — event-driven, not time-based.
            self._log("waiting for dispatcher to come online...")
            wait_until = time.time() + 45.0
            sub_ready = False
            while time.time() < wait_until:
                QApplication.processEvents()
                time.sleep(0.25)
                if self._ros_thread.bridge:
                    try:
                        n = self._ros_thread.bridge._matlab_run_pub \
                            .get_subscription_count()
                        if n > 0:
                            sub_ready = True
                            elapsed = 45.0 - (wait_until - time.time())
                            self._log(f"dispatcher ready (took {elapsed:.1f}s)")
                            break
                    except Exception:
                        pass
                if self._matlab_proc.poll() is not None:
                    self._log("ERROR: MATLAB exited during startup",
                              color=COL_RED)
                    self._matlab_proc = None
                    self._btn_start.setEnabled(True)
                    self._btn_spawn.setEnabled(True)
                    self._algo_combo.setEnabled(True)
                    return

            if not sub_ready:
                self._log("WARN: dispatcher didn't subscribe in 45s — "
                          "publishing anyway (transient_local will deliver "
                          "when it does subscribe)",
                          color=COL_AMBER)

        # Send run command to dispatcher
        if self._ros_thread.bridge:
            run_payload = {"op": "run", "algo": algo}
            self._ros_thread.bridge.publish_matlab_run(run_payload)
            self._log(f"dispatched: {algo}")
        else:
            self._log("ERROR: ROS bridge not ready", color=COL_RED)
            self._btn_start.setEnabled(True)
            self._btn_spawn.setEnabled(True)
            self._algo_combo.setEnabled(True)
            return

        # Update UI state — only NOW do we start drawing trails.
        self._t_start = time.time()
        self._experiment_active = True
        self._drawing_trails = True
        # E-Stop is always enabled in v4.1; no toggle needed

    def _on_estop(self):
        self._log("●  E-STOP", color=COL_RED)

        # 1. Immediate halt — publish zero Twist directly to every robot
        # (doesn't wait for MATLAB, doesn't wait for anything)
        if self._ros_thread.bridge:
            self._ros_thread.bridge.publish_zero_cmd_vel_to_all()

        # 2. Tell MATLAB to abort any running algorithm
        if self._ros_thread.bridge:
            self._ros_thread.bridge.publish_estop()

        # 3. If a spawn is in progress, abort it
        if self._spawn_state == "running":
            if self._ros_thread.bridge:
                self._ros_thread.bridge.publish_spawn_trigger(False)

        # 4. Set Block F back to dormant — operator must Spawn again
        # before Start works.
        if self._ros_thread.bridge:
            self._ros_thread.bridge.publish_block_f_mode("dormant")
        self._block_f_active = False

        # Settle delay so MATLAB algorithm sees the e-stop command
        # (Block F watchdog provides backup safety regardless)
        time.sleep(0.5)

        self._cleanup_after_experiment()

    # ── Helpers ────────────────────────────────────────────────
    def _reset_ekf(self, ns: str, x: float, y: float):
        """Failsafe estimator uses robot_localization, which needs an
        explicit /set_pose after a teleport (sim reset). The pose_mixer
        then picks up the corrected position automatically; heading comes
        from Marvelmind and needs no reset."""
        try:
            cmd = (
                f"ros2 service call /{ns}/set_pose "
                f"robot_localization/srv/SetPose "
                f"\"{{pose: {{header: {{frame_id: 'map'}}, "
                f"pose: {{pose: {{position: {{x: {x}, y: {y}, z: 0.01}}, "
                f"orientation: {{w: 1.0}}}}}}}}}}\"")
            subprocess.run(cmd, shell=True, capture_output=True, timeout=3)
        except Exception:
            pass

    def _cleanup_after_experiment(self):
        # Stop bag recording
        if self._bag_proc:
            try:
                self._bag_proc.send_signal(signal.SIGINT)
                self._bag_proc.wait(timeout=2)
            except Exception:
                try:
                    self._bag_proc.kill()
                except Exception:
                    pass
            self._bag_proc = None

        self._experiment_active = False
        self._drawing_trails = False
        # NOTE: do NOT clear _matlab_proc — the dispatcher stays alive
        # across experiments. We only clear it when it actually exits
        # (handled in _tick).
        self._t_start = None
        self._btn_spawn.setEnabled(True)
        # Start stays disabled until next Spawn (Block F now dormant after E-Stop)
        self._btn_start.setEnabled(self._block_f_active)
        self._algo_combo.setEnabled(True)
        # E-Stop always enabled
        self._btn_estop.setEnabled(True)
        self._refresh_status()

    def _tick(self):
        # MATLAB exit detection
        if self._matlab_proc and self._matlab_proc.poll() is not None:
            # Dispatcher exited (crash, manual exit, etc.)
            if self._experiment_active:
                self._log("MATLAB exited unexpectedly")
                self._cleanup_after_experiment()
            else:
                self._log("MATLAB dispatcher exited")
            self._matlab_proc = None  # next Start will relaunch

        # Time display
        if self._t_start is not None:
            self._lbl_time.setText(f"t={time.time() - self._t_start:.1f}s")
        else:
            self._lbl_time.setText("t=—")

        # Repaint arena
        self._arena.update()

    def _refresh_status(self):
        if self._ekf_state == "ready":
            self._lbl_ekf.setText(f"<span style='color:{COL_GREEN}'>●</span> EKF ready")
        else:
            self._lbl_ekf.setText(f"<span style='color:{COL_AMBER}'>●</span> EKF waiting")

        if self._safety_state == "ok":
            self._lbl_safety.setText(f"<span style='color:{COL_GREEN}'>●</span> Safety ok")
        else:
            self._lbl_safety.setText(
                f"<span style='color:{COL_RED}'>●</span> Safety {self._safety_state}")

    def _log(self, msg: str, color: str = COL_TEXT):
        ts = datetime.now().strftime("%H:%M:%S")
        line = (f"<span style='color:{COL_TEXT_DIM}'>{ts}</span>  "
                f"<span style='color:{color}'>{msg}</span>")
        self._log_widget.append(line)

    def _resolve_config(self, cli_path: Optional[str]) -> Path:
        if cli_path:
            p = Path(cli_path).expanduser()
            if p.exists():
                return p
            QMessageBox.critical(None, "Config not found", str(p))
            sys.exit(1)
        # Default: ~/gt_lab_v5/config/experiment.yaml
        p = Path.home() / "gt_lab_v5" / "config" / "experiment.yaml"
        if not p.exists():
            QMessageBox.critical(None, "Config not found",
                f"Expected: {p}\nUse --config to specify another path.")
            sys.exit(1)
        return p

    def _find_matlab(self, hint: str) -> Optional[str]:
        # Priority: env var > YAML hint > shutil.which > common locations
        env_bin = os.environ.get("MATLAB_BIN")
        if env_bin and Path(env_bin).is_file():
            return env_bin

        if hint and hint != "auto":
            p = Path(hint).expanduser()
            if p.is_file():
                return str(p)

        which_result = shutil.which("matlab")
        if which_result:
            return which_result

        # Common locations
        for candidate in [
                "/usr/local/MATLAB/R2024b/bin/matlab",
                "/usr/local/MATLAB/R2024a/bin/matlab",
                "/usr/local/MATLAB/R2023b/bin/matlab",
                "/usr/local/MATLAB/R2023a/bin/matlab"]:
            if Path(candidate).is_file():
                return candidate
        return None

    # ── Window close ─────────────────────────────────────────────
    def closeEvent(self, event):
        if self._experiment_active:
            self._on_estop()
        # Tell MATLAB dispatcher to shut down cleanly
        if self._matlab_proc and self._matlab_proc.poll() is None:
            try:
                if self._ros_thread.bridge:
                    self._ros_thread.bridge.publish_matlab_run(
                        {"op": "exit"})
                # Give it a moment, then terminate if still alive
                time.sleep(0.5)
                if self._matlab_proc.poll() is None:
                    self._matlab_proc.terminate()
            except Exception:
                pass
        if self._ros_thread:
            self._ros_thread.shutdown()
        event.accept()


# ════════════════════════════════════════════════════════════════
# Entry point
# ════════════════════════════════════════════════════════════════

def main():
    parser = argparse.ArgumentParser(
        description="GT Lab v5 GUI orchestrator")
    parser.add_argument("--config", type=str, default=None,
        help="Path to experiment.yaml (default: ~/gt_lab_v5/config/experiment.yaml)")
    parser.add_argument("--size", type=str, default=None,
        help="Window size as WxH (e.g., 1024x768). Overrides YAML.")
    parser.add_argument("--headless", action="store_true",
        help="Launch MATLAB without desktop (production mode)")
    parser.add_argument("--visible", action="store_true",
        help="Launch MATLAB with desktop (default)")
    parser.add_argument("--no-launch-matlab", action="store_true",
        help="GUI-only mode for testing — Start button does nothing")
    args = parser.parse_args()

    app = QApplication(sys.argv)
    app.setApplicationName("GT Lab v5")
    win = MainWindow(args)
    win.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
