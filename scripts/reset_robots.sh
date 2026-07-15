#!/usr/bin/env bash
# reset_robots.sh — teleport robots to spawn positions via Gazebo service
# Usage: bash scripts/reset_robots.sh
CFG="${HOME}/gt_lab_v5/config/experiment.yaml"
python3 -c "
import yaml, subprocess, sys
with open('${CFG}') as f: cfg = yaml.safe_load(f)
for ns, r in cfg['robots'].items():
    if not isinstance(r, dict): continue
    x, y, yaw = r.get('x',0), r.get('y',0), r.get('yaw',0)
    import math
    qz, qw = math.sin(yaw/2), math.cos(yaw/2)
    cmd = f'''ros2 service call /set_entity_state gazebo_msgs/srv/SetEntityState \"{{state: {{name: \\\"{ns}\\\", pose: {{position: {{x: {x}, y: {y}, z: 0.01}}, orientation: {{z: {qz}, w: {qw}}}}}, reference_frame: world}}}}\"'''
    print(f'  Resetting {ns} → ({x:.2f}, {y:.2f})')
    subprocess.run(cmd, shell=True, capture_output=True)
print('Reset complete.')
"
