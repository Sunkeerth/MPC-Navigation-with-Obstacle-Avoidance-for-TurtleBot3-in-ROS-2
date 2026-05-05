# MPC Nav Proj – Fixed & Complete

## What was wrong (from screenshots)

| Symptom | Root cause | Fix applied |
|---------|-----------|-------------|
| Robot drives into walls | No obstacle stop distance in MPC loop | Added `OBSTACLE_STOP_DIST = 0.35m` hard-stop + speed reduction ramp from `0.80m` |
| Robot doesn't steer around obstacle | Pure stop-and-wait logic | Added full reactive **avoidance mode** – picks best side (left/right) and rotates around obstacle, then re-attaches to path |
| Path is jerky / not smooth | Waypoints fed directly to tracker | `path_smoother.py` now runs **cubic spline interpolation** (arc-length parameterised) before giving to MPC |
| Dynamic obstacles crash robot | No dynamic object handling | `dynamic_obstacle_spawner.py` spawns Gazebo boxes in front of robot; avoidance mode handles them automatically |

---

## Architecture

```
waypoints.yaml
     │
     ▼
path_smoother ──► /smooth_path (nav_msgs/Path)
                       │
                       ▼
              mpc_controller ◄── /scan (LaserScan)
                       │         /odom (Odometry)
                       ▼
                  /cmd_vel (Twist)

obstacle_avoidance ──► /obstacle_markers (debug viz)
dynamic_obstacle_spawner ──► Gazebo spawn/delete
```

---

## Key Parameters (mpc_controller.py)

```python
N  = 10          # MPC prediction horizon (steps)
DT = 0.1         # Time step

# Obstacle distances
OBSTACLE_STOP_DIST  = 0.35  # m – hard stop, begin avoidance turn
OBSTACLE_SLOW_DIST  = 0.80  # m – start reducing speed
FRONT_ANGLE_HALF    = 0.52  # rad (~30°) – cone in front

# Speed limits
V_MAX   = 0.22   # TurtleBot3 max linear (m/s)
OMEGA_MAX = 2.0  # rad/s
```

**Tuning tips:**
- Robot still hits walls → decrease `OBSTACLE_STOP_DIST` to `0.40`
- Robot stops too early → decrease to `0.25`
- Avoidance turns are too wide → reduce `avoidance_dir * OMEGA_MAX * 0.5` to `0.3`
- MPC tracking is wobbly → increase `W_CTE` (currently `8.0`)

---

## Build & Run

```bash
# 1. Copy this package into your workspace
cp -r mpc_nav_proj_fixed ~/mpc_ws/src/mpc_nav_proj

# 2. Install Python deps
pip3 install scipy numpy

# 3. Build
cd ~/mpc_ws
colcon build --packages-select mpc_nav_proj --symlink-install

# 4. Source
source install/setup.bash

# 5. Launch Gazebo + TurtleBot3 first (as before), then:
ros2 launch mpc_nav_proj mpc_nav.launch.py

# 6. To test dynamic obstacles:
ros2 launch mpc_nav_proj mpc_nav.launch.py use_dynamic_obstacles:=true

# 7. Custom waypoints:
ros2 launch mpc_nav_proj mpc_nav.launch.py \
  waypoints_file:=/path/to/your/waypoints.yaml
```

---

## How obstacle avoidance works

```
Normal tracking (MPC)
        │
        │ front_dist < 0.80m?
        ▼
  Reduce speed proportionally
        │
        │ front_dist < 0.35m?
        ▼
  Enter AVOIDANCE MODE
  - Pick side with more clearance (left_clear vs right_clear)
  - Rotate in that direction at 60% max omega
  - Move forward at 40% max speed
  - Continue until CTE to path < 0.15m AND front clear
        │
        ▼
  Re-attach to path (resume MPC)
```

Dynamic obstacles are handled identically – the lidar sees them the same as static ones.

---

## Waypoints YAML format

```yaml
waypoints:
  - {x: 0.0, y: 0.0}
  - {x: 1.0, y: 0.5}
  ...
```
