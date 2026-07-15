# GT Lab v2 — Contracts

Authoritative interface specification. Change code → update this file.

## Topics (per robot, ×N)

| Topic | Type | From | To | Rate | QoS |
|-------|------|------|----|------|-----|
| `/tb3_i/ground_truth` | Odometry | Gazebo | Block B | 30 Hz | Best-Effort |
| `/tb3_i/odom` | Odometry | Gazebo/TB3 | Block C | 30 Hz | Best-Effort |
| `/tb3_i/imu` | Imu | Gazebo/TB3 | Block C | 200 Hz | Best-Effort |
| `/tb3_i/marvelmind/pose` | PoseWithCovarianceStamped | Block B / driver | Block C | 16 Hz | Reliable |
| `/tb3_i/odometry/filtered` | Odometry | Block C | MATLAB, F, G | 30 Hz | Reliable |
| `/tb3_i/u` | Vector3Stamped | MATLAB | Block F | ctrl_hz | Reliable |
| `/tb3_i/cmd_vel` | Twist | Block F | Gazebo/TB3 | 30 Hz | Reliable |
| `/tb3_i/scan` | LaserScan | Gazebo/TB3 | (unused, available) | 5 Hz | Best-Effort |

## Topics (global)

| Topic | Type | From | To | Rate | QoS |
|-------|------|------|----|------|-----|
| `/gt_lab/safety_status` | String JSON | Block G | Block F, MATLAB | 10 Hz | Reliable |

## Algorithm Contract

```matlab
function [U, done, reason] = name(X, roles, params, t)
%  X:      5×N [x;y;θ;vx;vy]    — filtered odometry
%  roles:  1×N cell              — from experiment.yaml
%  params: struct                — from algorithms/<n>.yaml
%  t:      double                — seconds since start
%  U:      2×N [ux;uy]           — point-mass velocity (m/s)
%  done:   logical               — true = end experiment
%  reason: char                  — why
```

Single-integrator: ẋ=ux, ẏ=uy. Heading handled by Block F.
