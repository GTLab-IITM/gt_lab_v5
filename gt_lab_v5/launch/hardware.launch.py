"""
GT Lab v5 — Hardware Launch
══════════════════════════════

v5 architectural change vs v4:
  The state estimator (robot_localization EKF + pose_mixer) now runs
  ON EACH ROBOT'S Pi, not on the host. Each robot publishes its own
  /<ns>/odometry/mixed. This launch SUBSCRIBES to those topics; it no
  longer computes any estimate.

This launch brings up (host side only):
  - Backstepping tracker per robot — starts DORMANT, consumes
    /<ns>/odometry/mixed
  - Spawn Controller (singleton, dormant — triggered by GUI)
  - Block G (Safety Monitor) singleton

NOT launched here — prerequisites that must already be running:
  ON EACH ROBOT'S Pi:
    - turtlebot3_bringup           (/<ns>/odom, /<ns>/imu, /<ns>/cmd_vel)
    - Marvelmind beacon bridge     (/<ns>/marvelmind_pose)
    - marvelmind_bridge + imu_relay  (systemd services: clean MM + IMU)
    - tb3_pose_mixer state estimator:
        ros2 launch tb3_pose_mixer state_estimator.launch.py \
             robot_ns:=tb3_X launch_relays:=false
      -> publishes /<ns>/odometry/mixed   (THE topic this host consumes)
  ON THE HOST:
    - MATLAB (launched by the GUI on first Start)
    - GUI (separate command: python3 gt_lab_gui.py)

Operating flow:
  1. On EACH robot Pi: launch the pose-mixer state estimator (above).
     Confirm /<ns>/odometry/mixed is publishing (~20 Hz) for every robot
     BEFORE continuing. On WiFi this can take 60-120 s to appear.
  2. Place robots roughly at their YAML spawn positions.
  3. On the host: ros2 launch gt_lab_v5 hardware.launch.py
  4. On the host: python3 gt_lab_gui.py
  5. Click Spawn -> Spawn Controller drives robots to exact spawn
                   positions. Tracker stays DORMANT.
  6. Spawn complete -> GUI activates the tracker (mode=active, via the
                   latched /gt_lab/block_f_mode topic).
  7. Click Start -> MATLAB integrates the virtual particle and publishes
                   /<ns>/reference; the tracker follows it.

Why the estimator moved to the Pi:
  Running N robot_localization + pose_mixer instances on one host, fed by
  raw sensor topics streamed over WiFi, put the noisy/jittery raw data on
  the air and centralised the compute. Doing estimation locally means only
  the clean /<ns>/odometry/mixed crosses the network, and compute scales
  with the fleet instead of bottlenecking on one PC.

Network requirements:
  - All machines (host + every Pi) share the same ROS_DOMAIN_ID
  - chrony synchronises wall clocks across all machines
  - Dedicated WiFi router (not shared with other lab traffic)

Usage:
  ros2 launch gt_lab_v5 hardware.launch.py
"""
import os
import yaml

from launch import LaunchDescription
from launch.actions import TimerAction, LogInfo
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


DEFAULT_CFG = os.path.expanduser("~/gt_lab_v5/config/experiment.yaml")


def _load_cfg():
    path = os.environ.get("GT_LAB_CONFIG", DEFAULT_CFG)
    with open(path) as f:
        return yaml.safe_load(f)


def _load_spawn_cfg():
    """Load spawn_controller.yaml; return params dict with defaults."""
    paths = [
        os.path.expanduser("~/gt_lab_v5/config/spawn_controller.yaml"),
        os.path.join(
            get_package_share_directory("gt_lab_v5"),
            "config", "spawn_controller.yaml"),
    ]
    for p in paths:
        if os.path.isfile(p):
            with open(p) as f:
                return yaml.safe_load(f) or {}
    return {}


def generate_launch_description():
    cfg = _load_cfg()
    spawn_cfg = _load_spawn_cfg()

    robots = cfg.get("robots", {})
    N = len(robots)
    W = float(cfg["arena"]["width"])
    H = float(cfg["arena"]["height"])

    # v_max / w_max / watchdog are shared by tracker and spawn controller.
    # float() guards against YAML integers (rclpy Humble rejects an int for
    # a parameter declared double -- e.g. w_max: 2 would crash the node).
    v_max = float(cfg["feedback_linearization"]["v_max"])
    w_max = float(cfg["feedback_linearization"]["w_max"])
    watchdog = float(cfg["safety"]["watchdog_timeout"])
    bs_cfg = cfg.get("backstepping", {})

    ld = LaunchDescription()
    ld.add_action(LogInfo(
        msg=f"[gt_lab_v5 hardware] N={N} arena={W}x{H}m  (estimator runs on each Pi)"))
    ld.add_action(LogInfo(
        msg="[gt_lab_v5 hardware] Prerequisite per robot: "
            "tb3_pose_mixer state_estimator publishing /<ns>/odometry/mixed"))
    ld.add_action(LogInfo(
        msg="[gt_lab_v5 hardware] tracker starts DORMANT -- GUI activates after Spawn"))

    # Per robot: backstepping tracker only (consumes /<ns>/odometry/mixed,
    # which the robot's own Pi publishes). Staggered to spread DDS discovery.
    for idx, (ns, robot_cfg) in enumerate(robots.items()):
        delay = 0.2 + idx * 0.5
        tracker = Node(
            package="gt_lab_v5",
            executable="backstepping_tracker",
            namespace=ns, name="backstepping_tracker",
            output="screen",
            parameters=[{
                "use_sim_time": False,
                "robot_namespace": ns,
                "k1": float(bs_cfg.get("k1", 1.0)),
                "k2": float(bs_cfg.get("k2", 5.0)),
                "k3": float(bs_cfg.get("k3", 2.0)),
                "v_max": v_max,
                "w_max": w_max,
                "watchdog_timeout": watchdog,
                "control_rate": float(bs_cfg.get("control_rate", 50.0)),
                "vd_min": float(bs_cfg.get("vd_min", 1e-3)),
            }])
        ld.add_action(TimerAction(period=delay, actions=[tracker]))

    # Spawn Controller (singleton) -- dormant until GUI triggers
    spawn_params = {
        "use_sim_time": False,
        "config_path": os.environ.get("GT_LAB_CONFIG", DEFAULT_CFG),
        "pos_tolerance": float(spawn_cfg.get("pos_tolerance", 0.08)),
        "yaw_tolerance": float(spawn_cfg.get("yaw_tolerance", 0.10)),
        "k_pivot": float(spawn_cfg.get("k_pivot", 0.8)),
        "k_v": float(spawn_cfg.get("k_v", 0.4)),
        "k_w_drive": float(spawn_cfg.get("k_w_drive", 0.5)),
        "v_max": float(spawn_cfg.get("v_max", v_max)),
        "w_max": float(spawn_cfg.get("w_max", w_max)),
        "phase_switch_threshold": float(
            spawn_cfg.get("phase_switch_threshold", 0.20)),
        "convergence_required_ticks": int(
            spawn_cfg.get("convergence_required_ticks", 10)),
        "max_duration": float(spawn_cfg.get("max_duration", 30.0)),
        "control_hz": float(spawn_cfg.get("control_hz", 20.0)),
    }
    spawn_delay = 0.2 + N * 0.5 + 1.0
    ld.add_action(TimerAction(
        period=spawn_delay,
        actions=[Node(
            package="gt_lab_v5",
            executable="spawn_controller",
            name="spawn_controller",
            output="screen",
            parameters=[spawn_params])]))

    # Block G -- Safety Monitor (singleton, delayed until trackers are up)
    block_g_delay = 0.2 + N * 0.5 + 2.0
    ld.add_action(TimerAction(
        period=block_g_delay,
        actions=[Node(
            package="gt_lab_v5",
            executable="block_g_safety",
            name="block_g_safety",
            output="screen",
            parameters=[{"use_sim_time": False}])]))

    return ld
