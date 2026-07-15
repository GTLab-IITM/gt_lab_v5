# GT Lab — Changelog

Each version is a **named, reversible delta** from the previous one.

---

## v4.1 (current) — Spawn Controller + Block F Modes + Three-Button GUI

**Major change:** Rendezvous-to-spawn is no longer a MATLAB algorithm.
It's now a separate Python ROS 2 node (`spawn_controller`) that publishes
`cmd_vel` directly, **bypassing Block F entirely**. Block F has dormant/
active modes; it starts dormant on hardware launch and is activated by
the GUI only after the Spawn Controller reports convergence.

This makes the spawn motion natural (pivot → drive → align yaw, exactly
like manual TurtleBot driving) instead of curved (FB linearization
controls the offset point, not the robot center).

### Added

- **`spawn_controller` ROS 2 node** — `gt_lab_v5/spawn_controller.py`.
  Per-robot 3-phase state machine (PIVOT → DRIVE → ALIGN → DONE).
  Publishes `/tb3_i/cmd_vel` directly. Dormant until triggered by GUI
  via `/gt_lab/spawn_trigger` (latched Bool). Reports state via
  `/gt_lab/spawn_status` (latched String JSON).
- **`config/spawn_controller.yaml`** — gains, tolerances, K consecutive
  convergence ticks, timeout. Tunable without rebuild.
- **Block F dormant/active modes** —
  Block F subscribes to `/gt_lab/block_f_mode` (latched String).
  In **dormant** mode, it does NOT publish `cmd_vel` (except safety
  overrides — Block G's veto power still reaches the robot).
  In **active** mode, it operates as in v4.
  Block F starts dormant on hardware launch.
- **GUI three buttons** — Spawn ⊕, Start ▶, E-Stop ⏹.
  Start is **interlocked** — disabled until Block F is active
  (i.e., until at least one successful Spawn).
  E-Stop publishes zero `Twist` directly from GUI Python — immediate
  halt, doesn't wait for MATLAB.
- **Convergence-based termination throughout** —
  - Spawn Controller declares done when all robots within tolerance
    for K consecutive ticks (default K=10 at 20 Hz = 0.5 s of stability).
  - GUI waits for MATLAB dispatcher via subscription-count polling
    (event-driven, not `time.sleep(N)`).
  - Timeouts exist only as safety nets.
- **Three new global topics** —
  - `/gt_lab/spawn_trigger` (Bool, latched) — GUI → Spawn Controller
  - `/gt_lab/spawn_status` (String JSON, latched) — Spawn Controller → GUI
  - `/gt_lab/block_f_mode` (String, latched) — GUI → Block F

### Modified

- **`block_f_feedback_lin.py`** —
  - Added mode state (dormant/active)
  - Added `/gt_lab/block_f_mode` subscription (latched)
  - `_hold_tick` respects dormant mode (silent except safety overrides)
  - Safety violation publishes zero regardless of mode
- **`gt_lab_gui.py`** —
  - Reset button replaced by Spawn button
  - New `_on_spawn`, `_on_spawn_status` handlers
  - E-Stop rewritten to publish zero `Twist` directly (immediate halt)
  - `_on_start` simplified — no reset, no rendezvous flag; interlocked
    on `_block_f_active`
  - `_cleanup_after_experiment` — Block F set to dormant on cleanup
  - Removed `start_resets_robots` and `rendezvous_before_start` logic
  - Removed `_do_reset`, `_on_reset`, `/reset_world` calls
  - Subscription-count polling for MATLAB dispatcher startup
  - Explicit `ROS_DOMAIN_ID` passthrough to MATLAB subprocess
- **`gt_lab_dispatcher.m`** —
  - Stripped rendezvous special-case branch
  - Returned to v3-style simple flow (queue → plot_trajectories_live → done)
  - Kept TRANSIENT_LOCAL durability subscription for race-condition fix
- **`gt_lab_v5/launch/hardware.launch.py`** —
  - Launches `spawn_controller` node alongside existing blocks
  - Reads `config/spawn_controller.yaml` for gains/tolerances
  - Block F starts dormant
- **`gt_lab_v5/launch/sim.launch.py`** —
  - Same updates as hardware.launch.py
- **`config/experiment.yaml`** —
  - Removed `gui.start_resets_robots` field
  - Removed `gui.rendezvous_before_start` field
  - Header updated to v4.1
  - GUI section documents the three-button interlock
- **`gt_lab_v5/setup.py`** — version 4.1.0; registered `spawn_controller`
  entry point
- **`gt_lab_v5/package.xml`** — version 4.1.0
- **`__init__.py`** — version 4.1.0

### Removed

- `matlab/algorithms/rendezvous_to_spawn.m` (replaced by Python spawn_controller)
- `config/algorithms/rendezvous_to_spawn.yaml` (replaced by `spawn_controller.yaml`)
- GUI's `_do_reset`, `_on_reset` methods
- GUI's `_btn_reset` button
- `experiment.yaml` `gui.start_resets_robots` field
- `experiment.yaml` `gui.rendezvous_before_start` field

### Unchanged from v4

- Custom EKF integration (`tb3_marvelmind_ekf_custom` is still Block C)
- Per-robot `ekf_overrides` in `experiment.yaml`
- `ctrl_hz: 20`
- Block B (sim ground truth bridge)
- Block G (safety monitor)
- All non-rendezvous MATLAB algorithms
- `plot_trajectories_live.m`
- `RobotStateStore.m`, `+gt_lab_yaml/load.m`, `startup_ros2.m`
- All algorithm YAMLs (except removed rendezvous)
- Tests, scripts

### Reverting v4.1 → v4

v4 and v4.1 are independent — coexist cleanly as separate workspace
artifacts. To revert (e.g., to test the old FB-lin rendezvous):

```bash
unzip gt_lab_v4_original.zip -d ~/         # the v4 zip if you kept it
ln -sf ~/gt_lab_v4_original/gt_lab_v5 ~/ros2_ws/src/gt_lab_v5
cd ~/ros2_ws
colcon build --packages-select gt_lab_v5
source install/setup.bash
```

The v4 version uses MATLAB rendezvous through Block F. The v4.1 version
uses the Python spawn_controller bypassing Block F.

### Why This Change

User pushed back through several design iterations:
1. "Rendezvous should not use FB lin at any cost"
2. "Spawn and algorithm are sequential — where does Block F appear when
   MATLAB isn't running?"
3. "Block F should not be active or even instantiated during spawn"
4. "Hardcoding 5-10 seconds isn't good practice"

v4.1 addresses all four points:
1. Spawn Controller bypasses Block F entirely
2. Block F is genuinely uninvolved during spawn (dormant state)
3. Block F's dormant mode means it's not publishing — effectively absent
   from the data flow
4. Convergence-based termination throughout; timeouts only as safety nets

### Build Stats

| Metric | v4.0 | v4.1 |
|--------|------|------|
| Total files | 41 | 42 |
| Added files | — | 2 (spawn_controller.py, spawn_controller.yaml) |
| Removed files | — | 2 (rendezvous_to_spawn.m, .yaml) |
| Modified files | — | 7 |
| Global topics | 4 | 7 (+spawn_trigger, spawn_status, block_f_mode) |
| Algorithm count (selectable) | 4 | 4 (rendezvous no longer an algorithm) |
| External dependencies | 1 (tb3_marvelmind_ekf_custom) | 1 (unchanged) |

---

## v4 — Custom EKF + Rendezvous (deprecated)

**Major change:** Replaced `robot_localization` with `tb3_marvelmind_ekf_custom`
in BOTH sim and hardware modes. Same external contract on
`/<ns>/odometry/filtered`, but with wrap-aware innovation, calibrated
covariance, and 20 Hz output rate.

### Added

- **Custom EKF integration** — `tb3_marvelmind_ekf_custom` is now Block C
  in both sim and hardware modes. Brings three nodes per robot:
  `marvelmind_bridge`, `imu_relay`, `ekf_custom_node`.
- **`ekf_defaults` section** in `experiment.yaml` — global defaults for the
  custom EKF (sigma_x, sigma_y, sigma_yaw, gyro_sigma, update_hz, beacon_*)
- **Per-robot `ekf_overrides`** — optional under `robots.<ns>` —
  for individual calibration values. Implements Option B from the build plan.
- **`rendezvous_to_spawn` built-in algorithm** —
  - `matlab/algorithms/rendezvous_to_spawn.m`
  - `config/algorithms/rendezvous_to_spawn.yaml`
  - P-controller drives robots to YAML spawn positions before the
    actual algorithm runs. Position + yaw alignment.
- **`gui.rendezvous_before_start` flag** — opt-in pre-experiment
  alignment. Recommended `true` for hardware, `false` for sim.
- **Dispatcher rendezvous support** — `gt_lab_dispatcher.m` accepts
  `"rendezvous": true` in the run command. Runs rendezvous_to_spawn first,
  then the actual algorithm. Aborts on rendezvous failure (does NOT run
  the algorithm if rendezvous times out).
- **Hardware launch file** — `hardware.launch.py` rewritten to use the
  custom EKF, omits Gazebo and Block B (Pi-side Marvelmind driver replaces it).

### Modified

- **`block_b_gt_bridge.py`** —
  - Output topic renamed: `marvelmind/pose` → `marvelmind_pose`
    (matches input topic the custom EKF's `marvelmind_bridge` subscribes to)
  - Default noise sigmas updated to calibrated hardware values
  - Separate `sigma_x` (0.0091) and `sigma_y` (0.0053), was symmetric in v3
  - Default `update_hz: 10.0` (was 16.0) — matches real Marvelmind
- **`sim.launch.py`** —
  - Replaced `robot_localization`'s `ekf_node` with `IncludeLaunchDescription`
    of `ekf_custom.launch.py`
  - Passes per-robot `ekf_overrides` as launch arguments
  - Reads `gazebo.show_client` from `experiment.yaml`
- **`hardware.launch.py`** — fully rewritten (was a v3 placeholder)
- **`experiment.yaml`** —
  - Added `ekf_defaults:` section with calibrated values
  - Added optional `ekf_overrides:` per robot
  - Removed `ekf:` section (now in EKF package's own YAML)
  - `control.ctrl_hz: 20` (was 30)
  - `gui.rendezvous_before_start: false` (default)
- **`gt_lab_dispatcher.m`** — accepts optional `rendezvous` field;
  runs `rendezvous_to_spawn` first when true; aborts on failure
- **`gt_lab_gui.py`** — reads `gui.rendezvous_before_start`; includes
  rendezvous flag in run command; excludes `rendezvous_to_spawn` from
  the algorithm dropdown (built-in, not user-selectable)
- **`package.xml`** —
  - Removed `<depend>robot_localization</depend>`
  - Added `<exec_depend>tb3_marvelmind_ekf_custom</exec_depend>`
- **Version bumped** to 4.0.0 throughout

### Removed

- `gt_lab_v5/config/ekf_sim.yaml`
- `gt_lab_v5/config/ekf_real.yaml`
- `robot_localization` runtime dependency

### Unchanged from v3

- Block F (`block_f_feedback_lin.py`) — no code changes
- Block G (`block_g_safety.py`) — no code changes
- All non-rendezvous algorithms — `.m` files identical
- All algorithm YAMLs (except the new rendezvous one)
- GUI structure — only added rendezvous flag read & dropdown filter
- `plot_trajectories_live.m` — works unchanged with rendezvous as an algorithm
- All utility code (`gt_lab_yaml`, `RobotStateStore`, `startup_ros2`)
- Tests, scripts

### Reverting v4 → v3

v3 and v4 are independent ROS packages. To go back:

```bash
unzip gt_lab_v3.zip -d ~/
ln -sf ~/gt_lab_v3/gt_lab_v3 ~/ros2_ws/src/gt_lab_v3
cd ~/ros2_ws
colcon build --packages-select gt_lab_v3
source install/setup.bash
ros2 launch gt_lab_v3 sim.launch.py
```

Both versions coexist. v3 uses `robot_localization`; v4 uses the custom
EKF. They don't share package names or topic name conventions in Block
B (v3 outputs `marvelmind/pose`, v4 outputs `marvelmind_pose`).

### Build Stats

| Metric | v3 | v4 |
|--------|----|----|
| Total files | 40 | 41 (+rendezvous_to_spawn) |
| Modified files | — | 6 |
| New ROS topics in use | 11 | 11 (+ EKF internals) |
| External dependencies | 1 (robot_localization) | 1 (tb3_marvelmind_ekf_custom) |
| Algorithm count | 4 | 5 (rendezvous is +1) |

### Design Rationale

**Why custom EKF in BOTH modes** — sim/hardware parity. Algorithms tuned in
sim transfer cleanly to hardware. Single EKF to learn and trust. The
wrap-aware fix is valuable everywhere.

**Why per-robot ekf_overrides (Option B, not separate YAML per robot)** —
Most robots will use defaults. Only a handful of sigmas differ. Putting
overrides next to the robot's role and spawn position keeps each robot's
config in one place.

**Why rendezvous_to_spawn is a built-in algorithm, not a separate node** —
It uses the existing `plot_trajectories_live` infrastructure (state
subscription, /u publishing, safety integration). No new ROS topics or
nodes needed. Same algorithm contract as everything else.

**Why dispatcher aborts on rendezvous failure** — Safer than running the
algorithm from unknown positions. The operator should investigate and
retry.

---

## v3 — GUI Orchestrator

(See v3's CHANGELOG.)

## v2 — Lean Rebuild

(See v2's CHANGELOG.)

## v1 — Initial Architecture (Deprecated)
