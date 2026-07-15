# GT Lab v5 — Manual

**Lean multi-robot testbed with custom EKF, Spawn Controller, and GUI orchestrator.**
**ROS 2 Humble · MATLAB R2024b · Ubuntu 22.04**

---

## What's New in v4.1

v4.1 = v4 + dedicated **Spawn Controller** (Python ROS node) + **Block F dormant/active modes** + **three-button GUI**.

**The big change:** rendezvous-to-spawn is no longer a MATLAB algorithm. It's a separate Python ROS node (`spawn_controller`) that publishes `cmd_vel` directly, **completely bypassing Block F's feedback linearization**. Block F is in a `dormant` state during spawning and is activated by the GUI only after the Spawn Controller reports convergence.

**Why this matters:** the previous v4 design routed rendezvous through `/u` → Block F → `cmd_vel`. That meant the robot's offset point (not its center) converged to spawn, and the robot couldn't pivot in place. v4.1 lets the spawn motion use natural TurtleBot kinematics — pivot → drive → align yaw — directly.

**Operational changes:**
- Three explicit buttons: **Spawn ⊕**, **Start ▶**, **E-Stop ⏹**
- No more Reset button. No more `start_resets_robots` flag. No more `rendezvous_before_start` flag.
- E-Stop publishes zero `Twist` directly from the GUI (immediate halt — doesn't wait for MATLAB).
- Block F starts **dormant** on hardware launch. GUI activates it after the first Spawn completes.
- Interlock: Start is disabled until Spawn completes at least once (i.e., until Block F is active).

**Unchanged from v4:**
- Custom EKF (`tb3_marvelmind_ekf_custom`) is Block C in both sim and hardware
- Per-robot `ekf_overrides` in `experiment.yaml`
- `ctrl_hz: 20`
- Block F's FB lin math and safety integration
- All non-rendezvous algorithms

---

## 1. Quick Start

### 1.1 Sim Mode

```bash
# Prerequisites
sudo apt install -y ros-humble-desktop ros-humble-turtlebot3 \
    ros-humble-turtlebot3-gazebo ros-humble-turtlebot3-description \
    python3-colcon-common-extensions
pip3 install PyQt6

echo 'source /opt/ros/humble/setup.bash' >> ~/.bashrc
echo 'export TURTLEBOT3_MODEL=burger' >> ~/.bashrc
echo 'export ROS_DOMAIN_ID=66' >> ~/.bashrc    # pick your own
source ~/.bashrc

# Extract
unzip gt_lab_v5.zip -d ~/

# Workspace setup — single workspace contains both packages
mkdir -p ~/ros2_ws/src
ln -sf ~/gt_lab_v5/gt_lab_v5 ~/ros2_ws/src/gt_lab_v5
ln -sf ~/path/to/tb3_marvelmind_ekf_custom ~/ros2_ws/src/tb3_marvelmind_ekf_custom

cd ~/ros2_ws
colcon build --packages-select gt_lab_v5 tb3_marvelmind_ekf_custom
source install/setup.bash

# Launch
ros2 launch gt_lab_v5 sim.launch.py
python3 ~/gt_lab_v5/gt_lab_gui.py    # second terminal
```

Click **Spawn**, watch robots drive to spawn. Click **Start**, watch the algorithm run.

### 1.2 Hardware Mode

```bash
# On each TurtleBot3 Pi:
ros2 launch turtlebot3_bringup robot.launch.py    # /<ns>/odom, /<ns>/imu
# Plus your Marvelmind driver publishing /<ns>/marvelmind_pose

# On host:
ros2 launch gt_lab_v5 hardware.launch.py
python3 ~/gt_lab_v5/gt_lab_gui.py
```

Same three-button workflow: **Spawn → Start → (run) → E-Stop or natural end**.

---

## 2. Architecture

### 2.1 The Block Diagram (v4.1)

```
┌────────────────────────────────────────────────────────────────────┐
│                            GT Lab v5                              │
│                                                                     │
│  Block A         Block B         Block C            Spawn Ctrl     │
│  Sensors         Sensor Adapter  Custom EKF         (new in v4.1)   │
│                                                                     │
│  (Gazebo OR      (sim only —     marvelmind_bridge  Per-robot      │
│   TB3 Pi)         on hardware,   imu_relay          3-phase FSM    │
│                   Pi-side        ekf_custom_node    Direct cmd_vel │
│                   Marvelmind                        Bypass Block F │
│                   driver)                                          │
│      │                │              │                   │         │
│      └─ ground_truth ─┘              │                   │         │
│      └─ odom ────────────────────────│                   │         │
│      └─ imu ─────────────────────────│                   │         │
│                       └─ MM_pose ────│                   │         │
│                                       └─ filtered ───────│         │
│                                              │           │         │
│                                              ▼           │         │
│                                          ┌────────┐      │         │
│                                          │ MATLAB │      │         │
│                                          └───┬────┘      │         │
│                                              │ /u        │         │
│                                              ▼           │         │
│                                       ┌──────────────┐   │         │
│                                       │   Block F    │   │         │
│                                       │ (dormant/    │   │         │
│                                       │   active)    │   │         │
│                                       └──────┬───────┘   │         │
│                                              │           │         │
│                                              └─cmd_vel───┴────────▶│
│                                                                    │
│                              GUI (PyQt6)                            │
│                              ⊕ Spawn  ▶ Start  ⏹ E-Stop            │
│                              Coordinates: spawn_trigger,            │
│                                           block_f_mode,             │
│                                           matlab_run                │
└────────────────────────────────────────────────────────────────────┘
```

### 2.2 Topic Wiring (Authoritative)

**Per robot (×N):**

| Topic | Type | From | To | QoS |
|-------|------|------|----|-----|
| `/tb3_i/ground_truth` | Odometry | Gazebo (sim only) | Block B | Best-Effort |
| `/tb3_i/odom` | Odometry | Gazebo or TB3 Pi | Custom EKF | Best-Effort |
| `/tb3_i/imu` | Imu | Gazebo or TB3 Pi | Custom EKF (imu_relay) | Best-Effort |
| `/tb3_i/marvelmind_pose` | PoseWithCovStamped | Block B (sim) / Pi (hw) | Custom EKF (mm_bridge) | Reliable |
| `/tb3_i/marvelmind/pose` | PoseWithCovStamped | marvelmind_bridge | ekf_custom_node | Reliable |
| `/tb3_i/imu_relay` | Imu | imu_relay | ekf_custom_node | Best-Effort |
| `/tb3_i/odometry/filtered` | Odometry | ekf_custom_node | MATLAB, Block F, Block G, GUI, **Spawn Controller** | Reliable |
| `/tb3_i/u` | Vector3Stamped | MATLAB | Block F (when active) | Reliable |
| `/tb3_i/cmd_vel` | Twist | Block F **OR** Spawn Controller **OR** GUI E-Stop | Gazebo or TB3 Pi | Reliable |

The `/tb3_i/cmd_vel` topic has **three potential publishers** in v4.1. They never overlap in time:
- **Block F** publishes when in `active` mode and `/u` is arriving
- **Spawn Controller** publishes during spawn (Block F is dormant)
- **GUI** publishes a single zero `Twist` on E-Stop (immediate halt)

**Global topics:**

| Topic | Type | From | To | Purpose |
|-------|------|------|----|---------|
| `/gt_lab/safety_status` | String (JSON) | Block G | Block F, MATLAB, GUI, Spawn Controller | Per-robot safety, 10 Hz |
| `/gt_lab/command` | String (JSON) | GUI | MATLAB | Operator E-Stop signal |
| `/gt_lab/matlab_run` | String (JSON) | GUI | MATLAB dispatcher | Algorithm dispatch (transient_local) |
| `/gt_lab/experiment_done` | String | MATLAB | GUI | Algorithm completion |
| **`/gt_lab/spawn_trigger`** | **Bool** | **GUI** | **Spawn Controller** | **Start/abort spawn (latched)** |
| **`/gt_lab/spawn_status`** | **String (JSON)** | **Spawn Controller** | **GUI** | **idle/running/complete/aborted (latched)** |
| **`/gt_lab/block_f_mode`** | **String** | **GUI** | **Block F** | **dormant/active (latched)** |

Three topics added in v4.1 (bold). All three are latched (TRANSIENT_LOCAL durability) so late-joining subscribers immediately see the current state.

### 2.3 The Master State Bus

`/tb3_i/odometry/filtered` is produced by Block C (custom EKF). Everyone downstream reads it: MATLAB, Block F, Block G, Spawn Controller, GUI.

The custom EKF (`tb3_marvelmind_ekf_custom`) is shared between sim and hardware. Same code, same parameters, same output. The substitution between modes happens upstream: Block B (sim) vs Pi-side Marvelmind driver (hardware).

---

## 3. Timing, Rates, and Assumptions

### 3.1 Clocks

| Clock | Used in |
|---|---|
| Gazebo sim clock | Sim mode only — `use_sim_time: true` |
| Wall clock | Hardware mode — `use_sim_time: false` |

MATLAB always uses wall clock. Block F's staleness check skips when clocks differ by >1000 s.

### 3.2 Rate Budget

| Component | Rate | Why |
|-----------|------|-----|
| Gazebo physics | 1000 Hz | Sim solver stability |
| TB3 odom | 20 Hz (hw) / 30 Hz (sim) | TurtleBot3 hardcoded |
| TB3 IMU | 200 Hz | OpenCR native rate |
| Marvelmind | 10 Hz | Real beacon rate |
| Custom EKF predict + publish | 20 Hz | Matches fastest sensor (TB3 odom) |
| Algorithm (MATLAB) | 20 Hz | `control.ctrl_hz: 20` |
| Spawn Controller loop | 20 Hz | `spawn_controller.yaml` control_hz |
| Block F hold timer | 30 Hz | Smooth cmd_vel when active |
| Safety check (Block G) | 10 Hz | Adequate for 0.22 m/s robots |
| GUI repaint | 10 Hz | Smooth animation, low CPU |

### 3.3 No Hardcoded Sleeps

Every wait in v4.1 is event-driven:

| What | Mechanism |
|------|-----------|
| GUI waits for MATLAB dispatcher | Polls `publisher.get_subscription_count() > 0` (max 45s safety net) |
| GUI waits for spawn to complete | Subscribes to `/gt_lab/spawn_status`, reacts to "complete" |
| Spawn Controller termination | Convergence: all robots within tolerance for K consecutive ticks |
| Block F dormant→active | GUI publishes mode change; Block F's latched subscription handles it |

The TRANSIENT_LOCAL durability on `/gt_lab/matlab_run` solves the cold-start race: even if the GUI publishes the run command before MATLAB's dispatcher subscribes, the cached message is delivered when the subscription forms.

---

## 4. Closed-Loop Feedback Control (Algorithm Phase)

```
              ┌──────────────┐    U     ┌──────────┐
       ──────▶│  Controller   ├────────▶│  Block F  │
              │  (algorithm) │          │ (FB lin)  │
              └──────────────┘          └────┬──────┘
                       ▲                      │ v, ω
                       │                      ▼
                     X │                ┌──────────┐
              ┌──────────────┐           │ Robot     │
              │ Block C       │◀─────────│ (plant)   │
              │ (custom EKF)  │          └──────────┘
              └──────────────┘
```

This is the v3/v4 loop, unchanged. Block F is `active` during this phase.

**Loop pseudocode** (T = 50 ms):

```
At each tick k:
   X[k] ← read filtered state from EKF
   U[k] ← f(X[k], roles, params, k·T)
   publish U[k] to /tb3_i/u

Block F (always, at 30 Hz, in 'active' mode):
   if safety violation: publish zero
   elif watchdog expired: publish zero
   else: hold last (v, ω)
```

The algorithm publishes raw `U`. Block F handles clamping to `v_max=0.22`, `w_max=2.84`.

---

## 5. Spawn Controller (New in v4.1)

The Spawn Controller is a Python ROS 2 node (`gt_lab_v5.spawn_controller`). It runs continuously alongside the rest of the system but is **dormant** until triggered.

### 5.1 Per-Robot 3-Phase State Machine

Each robot operates independently in one of four phases:

```
        ┌─────────┐
        │  PIVOT  │   v = 0
        └────┬────┘   w = K_pivot · heading_error_to_target
             │
   |heading_err| < phase_switch_threshold (0.20 rad)
             │
             ▼
        ┌─────────┐
        │  DRIVE  │   v = K_v · distance_to_target
        └────┬────┘   w = K_w_drive · heading_error (correction)
             │
   distance < pos_tolerance (0.08 m)
             │
             ▼
        ┌─────────┐
        │  ALIGN  │   v = 0
        └────┬────┘   w = K_pivot · (spawn_yaw - theta)
             │
   |yaw_err| < yaw_tolerance (0.10 rad)
             │
             ▼
        ┌─────────┐
        │  DONE   │   v = 0, w = 0
        └─────────┘
```

If heading drifts too far during DRIVE (>2× phase_switch_threshold), the robot snaps back to PIVOT.

### 5.2 Termination

The controller exits when:

1. **Convergence (success):** All robots in DONE phase for K consecutive ticks (default K=10 at 20 Hz = 0.5 s of stability). The K-consecutive requirement filters out Marvelmind noise transients that could falsely register a single in-tolerance reading.

2. **Timeout (safety net):** `max_duration` seconds elapsed without convergence. Default 30 s. This is a backstop, not the primary mechanism — convergence is typically 3–15 s for minor adjustments.

3. **Safety violation:** Any robot reports a Block G safety condition.

4. **External abort:** GUI publishes `False` to `/gt_lab/spawn_trigger` (e.g., E-Stop pressed during spawn).

On termination (success or abort), the controller publishes a final zero `Twist` to every robot's `cmd_vel`.

### 5.3 Configuration

`config/spawn_controller.yaml`:

```yaml
# Convergence
pos_tolerance: 0.08         # m
yaw_tolerance: 0.10         # rad (~5.7°)
convergence_required_ticks: 10  # at 20 Hz = 0.5 s

# Phase transitions
phase_switch_threshold: 0.20   # rad (~11°) — pivot→drive switch

# Gains
k_pivot: 0.8        # rad/s per rad
k_v:     0.4        # m/s per m
k_w_drive: 0.5      # rad/s per rad

# Saturation
v_max: 0.22         # TurtleBot3 Burger linear limit
w_max: 2.84         # TurtleBot3 Burger angular limit

# Safety net
max_duration: 30.0  # s
control_hz: 20.0
```

Edit, save, restart hardware launch. Spawn Controller picks up the new values on next launch.

### 5.4 Topics

The Spawn Controller's interface:

```
SUBSCRIBES:
  /tb3_i/odometry/filtered     ← robot state (one per robot)
  /gt_lab/safety_status        ← Block G safety
  /gt_lab/spawn_trigger        ← True=start, False=abort (latched)

PUBLISHES:
  /tb3_i/cmd_vel               ← direct control (one per robot)
  /gt_lab/spawn_status         ← idle/running/complete/aborted (latched)
```

The status payload (JSON):

```json
{
  "state": "running",
  "reason": "elapsed 4.2s",
  "progress": {
    "tb3_1": {"phase": "drive", "dx": -0.12, "dy": 0.03, "dist": 0.124, "dyaw": 1.57},
    "tb3_2": {"phase": "align", "dx": 0.01, "dy": 0.02, "dist": 0.022, "dyaw": 0.31}
  },
  "ts": 1717612345.678
}
```

The GUI consumes this for the event log and to know when to activate Block F.

---

## 6. Block F Modes (New in v4.1)

Block F has two operational states:

### 6.1 Dormant (default at hardware launch)

- Block F does NOT publish to `/tb3_i/cmd_vel`
- Block F's hold timer ticks but produces no output
- The Spawn Controller is the active `cmd_vel` publisher
- **Safety override still works:** if Block G reports a violation, Block F publishes zero (overriding the Spawn Controller). This guarantees Block G's safety reaches the robot regardless of who's nominally in charge.

### 6.2 Active

- Block F operates as in v4 — subscribes to `/u`, computes `(v, ω)` via FB lin, publishes `cmd_vel` at 30 Hz
- Watchdog fires zero if `/u` stops for >`watchdog_timeout` (default 2 s)

### 6.3 Mode Transitions

Mode is controlled by `/gt_lab/block_f_mode` (latched String topic — "dormant" or "active"). The GUI publishes:

- `"dormant"` on hardware launch (default — Block F also starts dormant by default)
- `"active"` when the Spawn Controller reports `state: complete`
- `"dormant"` on E-Stop

Per-robot? No — `/gt_lab/block_f_mode` is global. All Block F instances change mode together.

### 6.4 Safety Override Semantics

In dormant mode, Block F's hold-tick does:

```python
if safety_violation:
    publish_zero_twist()      # ← always, even in dormant
    return
if mode == "dormant":
    return                     # ← otherwise stay silent
# active mode below...
```

Block G's safety thus reaches `cmd_vel` regardless of which controller is nominally in charge. This is by design.

---

## 7. Using the GUI

### 7.1 Launch

```bash
python3 ~/gt_lab_v5/gt_lab_gui.py                    # default
python3 ~/gt_lab_v5/gt_lab_gui.py --headless         # MATLAB no desktop
python3 ~/gt_lab_v5/gt_lab_gui.py --size 1024x768
python3 ~/gt_lab_v5/gt_lab_gui.py --no-launch-matlab # GUI only
python3 ~/gt_lab_v5/gt_lab_gui.py --config /path/to/other.yaml
```

### 7.2 Layout

```
┌────────────────────────────────────────────────────────────────────┐
│ ● GT Lab v5   EKF ready ●  Safety ok ●  N=2  t=12.3s            │
├──────────────────────────────────────────────────┬─────────────────┤
│         Arena view (live)                         │ Events          │
├──────────────────────────────────────────────────┴─────────────────┤
│ Algorithm: [pursuit_evasion_nash ▼] [⊕ Spawn] [▶ Start] [⏹ E-Stop]│
└────────────────────────────────────────────────────────────────────┘
```

### 7.3 Three Buttons

| Button | Color | What it does | Precondition |
|--------|-------|-------------|--------------|
| **⊕ Spawn** | Amber | Triggers Spawn Controller — drives robots to YAML positions. Block F stays dormant. | Not currently in experiment |
| **▶ Start** | Green | Runs selected algorithm via MATLAB. Block F is active. | Block F is active (i.e., at least one successful Spawn) |
| **⏹ E-Stop** | Red | Immediate zero `Twist` direct from GUI; tells MATLAB to abort; Block F→dormant | Always enabled |

The Start button is **disabled** at GUI startup. It enables only after a successful Spawn. This enforces the operational sequence.

### 7.4 Typical Workflow

```
1. Launch hardware:  ros2 launch gt_lab_v5 hardware.launch.py
2. Launch GUI:       python3 ~/gt_lab_v5/gt_lab_gui.py
3. Wait for EKF/Safety indicators to turn green
4. Click ⊕ Spawn
   - GUI publishes True to /gt_lab/spawn_trigger
   - Spawn Controller wakes up, runs 3-phase controller
   - Robots drive to spawn positions
   - On convergence, /gt_lab/spawn_status updates to "complete"
   - GUI activates Block F (publishes "active" to /gt_lab/block_f_mode)
   - Start button enables
5. Click ▶ Start
   - GUI launches MATLAB (first time only — ~10-25 s)
   - GUI waits for dispatcher subscription (event-driven, no hardcoded sleep)
   - GUI publishes run command via /gt_lab/matlab_run (transient_local)
   - MATLAB runs the algorithm through Block F
   - Robots execute the experiment
6. Experiment ends naturally OR ⏹ E-Stop pressed
   - Block F returns to dormant
   - Start button disabled until next Spawn
7. To run again: ⊕ Spawn → ▶ Start
```

### 7.5 MATLAB Persistence

First Start launches MATLAB + `gt_lab_dispatcher`. Stays alive across experiments. Subsequent Starts publish a new command — no relaunch.

If MATLAB crashes, the next Start relaunches it.

Closing the GUI sends `{"op": "exit"}` to the dispatcher.

---

## 8. Block Reference

### 8.1 Block B — Ground Truth Bridge (sim only)

Unchanged from v4. Simulates Marvelmind by adding calibrated Gaussian noise to Gazebo ground truth. Publishes to `/tb3_i/marvelmind_pose` (matching custom EKF input). Replaced by the Pi-side Marvelmind driver on hardware.

### 8.2 Block C — Custom EKF (`tb3_marvelmind_ekf_custom`)

Unchanged from v4. 5-state EKF `[x, y, θ, v, ω]` with wrap-aware innovation, Joseph covariance, Mahalanobis gating, NIS logging. 20 Hz output. Same code in both modes.

### 8.3 Block F — Feedback Linearization + Safety + Modes

**Updated in v4.1** with dormant/active states. See Section 6. FB lin math and watchdog unchanged.

### 8.4 Block G — Safety Monitor

Unchanged from v4. Role-blind geometric safety: boundary check, pairwise distance check. Publishes `/gt_lab/safety_status` at 10 Hz.

### 8.5 Spawn Controller — Pre-Experiment Alignment

**New in v4.1.** See Section 5. Python ROS node, 3-phase per-robot FSM, direct `cmd_vel` publishing, bypasses Block F entirely.

---

## 9. Writing Your Own Algorithm

Unchanged from v4. Algorithms still publish `/u` and go through Block F (when active).

### 9.1 The Contract

```matlab
function [U, done, reason] = my_algorithm(X, roles, params, t)
```

| Input | Shape | What it is |
|-------|-------|-----------|
| `X` | 5×N double | `[x; y; θ; vx; vy]` per robot |
| `roles` | 1×N cell | Role strings |
| `params` | struct | From algorithm YAML |
| `t` | double | Seconds since experiment start |

| Output | Shape | What it is |
|--------|-------|-----------|
| `U` | 2×N double | `[ux; uy]` per robot — point-mass velocity |
| `done` | logical | `true` to end |
| `reason` | char | Why it ended |

### 9.2 Adding a New Algorithm

1. Create `~/gt_lab_v5/matlab/algorithms/my_algo.m`
2. Create `~/gt_lab_v5/config/algorithms/my_algo.yaml` (with `max_duration`)
3. Restart GUI — `my_algo` appears in the dropdown

**Note:** Don't try to write a "rendezvous-style" algorithm. Rendezvous lives in the Spawn Controller (Python). Algorithms route through Block F (FB lin), which is the right choice for game-theoretic control.

---

## 10. Running Experiments

### 10.1 Hardware Workflow (Recommended)

```
1. Place robots roughly at YAML spawn positions
2. On each Pi:
   - turtlebot3_bringup
   - Marvelmind driver (publishes /<ns>/marvelmind_pose)
3. On host:
   - ros2 launch gt_lab_v5 hardware.launch.py
   - Wait ~5 s for EKF init (event-driven; arena view shows robots)
4. python3 ~/gt_lab_v5/gt_lab_gui.py
5. Verify EKF ready ● and Safety ok ●
6. Click ⊕ Spawn — robots drive precisely to YAML positions
7. Wait for "spawn complete" log message
8. Pick algorithm from dropdown
9. Click ▶ Start — algorithm runs
10. Experiment ends (timeout, capture, or other termination)
11. Robots stop; trails preserved
12. To run again:
    a. Kidnap robots back to rough spawn (optional — Spawn handles minor adjustments)
    b. Click ⊕ Spawn → ▶ Start
```

Between experiments, if EKF drift is a concern, stop and relaunch `hardware.launch.py` for a clean EKF state. This is the safe but slow path. The fast path (just click Spawn → Start again) works for short sessions.

### 10.2 Sim Workflow

Same as hardware, except:
- `ros2 launch gt_lab_v5 sim.launch.py` brings up Gazebo + everything
- No Pi setup needed
- Spawn is fast (sim has no real motion latency)

### 10.3 Results Folder

```
~/gt_lab_v5/results/<algo>_<timestamp>_gui/
├── bag/                       ← rosbag recording (cmd_vel, /u, /odometry/filtered, etc.)
└── (other artifacts as algorithms write them)
```

---

## 11. Hardware Integration

### 11.1 Prerequisites

**On each TurtleBot3 Pi:**

1. `turtlebot3_bringup` with namespace `tb3_i`:
   ```bash
   export TURTLEBOT3_MODEL=burger
   export ROS_NAMESPACE=tb3_1                    # one per Pi
   export ROS_DOMAIN_ID=66                       # same on all machines
   ros2 launch turtlebot3_bringup robot.launch.py
   ```

2. Marvelmind driver publishing `/tb3_1/marvelmind_pose`. Setup depends on your driver:
   - `marvelmind_ros2` (open-source)
   - Your custom service

**On the host:**

3. `tb3_marvelmind_ekf_custom` built in `~/ros2_ws/src/`
4. `gt_lab_v5` built in same workspace
5. PyQt6 installed
6. MATLAB R2024b with ROS Toolbox (run `startup_ros2` once)

**Network:**

7. All machines on same dedicated WiFi router
8. All machines share `ROS_DOMAIN_ID`
9. `chrony` running, synchronizing wall clocks

### 11.2 Launch Sequence (Hardware)

When you run `ros2 launch gt_lab_v5 hardware.launch.py`:

```
T = 0    : Read experiment.yaml + spawn_controller.yaml
T = 0.2s : Per robot (staggered 1s):
           ├── Include ekf_custom.launch.py (with ekf_overrides)
           │   - marvelmind_bridge waits for /<ns>/marvelmind_pose
           │   - imu_relay waits for /<ns>/imu
           │   - ekf_custom_node waits for first MM message
           └── Block F starts in DORMANT mode
T = ~1.5s: First Marvelmind message arrives → EKF initializes
           EKF publishes /<ns>/odometry/filtered at 20 Hz
T = N*1s + 1s: Spawn Controller starts (idle, waiting for trigger)
T = N*1s + 2s: Block G starts
T = ready: System idle
           - EKF publishing filtered odometry
           - Block F dormant (no cmd_vel output)
           - Spawn Controller idle (no cmd_vel output)
           - Block G checking safety
           - Robots stationary (TurtleBot3's internal cmd_vel timeout
             handles the absence of commands)
```

Then GUI is launched separately. First Spawn click activates the Spawn Controller. After convergence, Block F is activated.

### 11.3 Verifying the System

```bash
# Topic flow checks
ros2 topic hz /tb3_1/odom              # ~20 Hz from Pi
ros2 topic hz /tb3_1/imu               # ~200 Hz from Pi
ros2 topic hz /tb3_1/marvelmind_pose   # ~10 Hz from Pi
ros2 topic hz /tb3_1/odometry/filtered # ~20 Hz from custom EKF
ros2 topic hz /tb3_1/cmd_vel           # 0 Hz when idle (no one publishing)
                                        # 30 Hz during algorithm (Block F)
                                        # 20 Hz during spawn (Spawn Controller)

# Mode + status checks
ros2 topic echo /gt_lab/block_f_mode --once    # "dormant" initially
ros2 topic echo /gt_lab/spawn_status --once    # {"state":"idle",...}

# EKF stats (printed every 10s)
ros2 topic echo /rosout | grep ekf_custom_node

# Time sync check
chronyc tracking

# Spawn controller is up?
ros2 node list | grep spawn_controller
```

### 11.4 EKF Tuning

Unchanged from v4 — see your EKF package's README for calibration procedure (`calibrate_nis.py`, bag replay, etc.). Per-robot `ekf_overrides` go in `experiment.yaml` under each robot.

### 11.5 What's Identical Between Sim and Hardware

- Block C (custom EKF, exact same nodes)
- Block F (FB lin + modes)
- Block G (safety)
- Spawn Controller
- All algorithms
- `plot_trajectories_live.m`, `gt_lab_dispatcher.m`
- GUI
- All topic contracts downstream of `/odometry/filtered`

---

## 12. Troubleshooting

| Problem | Cause | Fix |
|---------|-------|-----|
| Start button stays disabled | Block F is still dormant — Spawn hasn't completed | Click Spawn first; wait for "spawn complete" log |
| Spawn says "robots not visible yet" | EKF hasn't received first MM message | Wait a few more seconds; check `ros2 topic hz /tb3_i/marvelmind_pose` |
| Spawn times out at 30s | Robot stuck, big initial offset, or beacon dropout | Investigate physically; raise `max_duration` if needed |
| Robot wobbles around spawn target | `pos_tolerance` too tight (default 0.08m) | Loosen to 0.10m or raise `gain` |
| Yaw alignment slow | `k_pivot` too low | Raise to 1.2 in spawn_controller.yaml |
| Block F never publishes during algorithm | Block F still dormant | Check Spawn completed; check `ros2 topic echo /gt_lab/block_f_mode --once` |
| Robots stutter during spawn | Block F is incorrectly active during spawn | Check GUI logic; mode should be "dormant" while Spawn Controller runs |
| Custom EKF not found at launch | Package not built | `colcon build --packages-select tb3_marvelmind_ekf_custom` |
| EKF stuck "waiting for first Marvelmind message" | Pi driver not running | Check Pi's Marvelmind driver |
| `/<ns>/odometry/filtered` not appearing | EKF crashed | `ros2 node list`, check stderr |
| `ros2 node list` missing nodes | ROS_DOMAIN_ID mismatch | Check `echo $ROS_DOMAIN_ID` on all machines |
| Clock drift / stale timestamps | chrony not syncing | `chronyc tracking` on each machine |
| First Start: nothing happens | Race condition (should be fixed) | Should not occur in v4.1 due to TRANSIENT_LOCAL durability; if it does, check `ros2 topic info /gt_lab/matlab_run --verbose` for QoS |
| GUI: spawn_status not arriving | spawn_controller node not running | `ros2 node list \| grep spawn` |
| MATLAB on wrong ROS_DOMAIN_ID | MATLAB's ROS Toolbox has its own preference | GUI now explicitly passes ROS_DOMAIN_ID; if still wrong, check MATLAB Preferences → ROS Toolbox |

---

## 13. Future Versions

### v5 — EKF on each Pi (Variant b)

Move the custom EKF stack onto each Pi. Only `/odometry/filtered` crosses WiFi.

### v6 — Python algorithm runtime

Add Python-based algorithm dispatcher alongside MATLAB. YAML toggle.

### v7 — Decentralized agents

Per-robot agent on each Pi, no central controller.

### v8 — Range-limited observability

Each agent sees only neighbors within sensor range.

---

## Appendix A: File Tree (v4.1)

```
gt_lab_v5/
├── MANUAL.md                                ← this file
├── CHANGELOG.md
├── contracts.md
├── README.md, LICENSE, .gitignore, Makefile
├── gt_lab_gui.py                            ← three buttons (Spawn/Start/E-Stop)
├── config/
│   ├── experiment.yaml                      ← v4.1 schema (no obsolete flags)
│   ├── spawn_controller.yaml                ← NEW: spawn controller tuning
│   └── algorithms/
│       ├── algorithm_zero.yaml
│       ├── cooperative_consensus.yaml
│       ├── pursuit_evasion_nash.yaml
│       └── target_defense_stackelberg.yaml
│       (rendezvous_to_spawn.yaml removed in v4.1)
├── gt_lab_v5/                               ← ROS 2 package
│   ├── package.xml, setup.py, setup.cfg
│   ├── gt_lab_v5/
│   │   ├── block_b_gt_bridge.py             ← unchanged from v4
│   │   ├── block_f_feedback_lin.py          ← MODIFIED: dormant/active modes
│   │   ├── block_g_safety.py                ← unchanged from v4
│   │   └── spawn_controller.py              ← NEW: 3-phase controller
│   └── launch/
│       ├── sim.launch.py                    ← MODIFIED: launches spawn_controller
│       └── hardware.launch.py               ← MODIFIED: launches spawn_controller
├── matlab/
│   ├── startup_ros2.m
│   ├── +gt_lab_yaml/load.m
│   ├── RobotStateStore.m
│   ├── plot_trajectories_live.m
│   ├── gt_lab_dispatcher.m                  ← MODIFIED: stripped rendezvous branch
│   └── algorithms/
│       ├── algorithm_zero.m
│       ├── cooperative_consensus.m
│       ├── pursuit_evasion_nash.m
│       └── target_defense_stackelberg.m
│       (rendezvous_to_spawn.m removed in v4.1)
├── tests/
├── scripts/
└── results/                                 ← auto-created per experiment

Separate package (sibling in ~/ros2_ws/src/):
tb3_marvelmind_ekf_custom/                    ← unchanged from v4
```

**Files added in v4.1:** 2 (`spawn_controller.py`, `spawn_controller.yaml`)
**Files modified in v4.1:** 7 (Block F, both launches, dispatcher, experiment.yaml, MANUAL, CHANGELOG)
**Files removed in v4.1:** 2 (`rendezvous_to_spawn.m`, `rendezvous_to_spawn.yaml`)
**Files unchanged in v4.1:** 32

---

## Appendix B: Reverting v4.1 → v4 → v3

Each version is a clean ROS package. To revert:

```bash
# To v4 (the FB-lin rendezvous version):
unzip gt_lab_v4_original.zip -d ~/         # if you have it
# Or extract just the changed files from v4 backup

# To v3 (robot_localization EKF):
unzip gt_lab_v3.zip -d ~/
ln -sf ~/gt_lab_v3/gt_lab_v3 ~/ros2_ws/src/gt_lab_v3
cd ~/ros2_ws && colcon build --packages-select gt_lab_v3
source install/setup.bash
ros2 launch gt_lab_v3 sim.launch.py
```

The packages coexist cleanly — different package names, different topic conventions in Block B.
