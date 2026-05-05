# 🤖 MPC Navigation with Obstacle Avoidance for TurtleBot3 in ROS 2

> ROS 2 + Gazebo MPC navigation for TurtleBot3. Follows cubic spline waypoints using SLSQP optimization, avoids obstacles via 2D LiDAR, and supports dynamic obstacle spawning. Built with ROS 2 Humble on Ubuntu 22.04.

---

## 📽️ Demo Video

[![MPC Navigation Demo](https://img.shields.io/badge/Watch%20Demo-Google%20Drive-blue?style=for-the-badge&logo=googledrive)](https://drive.google.com/file/d/1VMEDxXgtheThpVyYNP3v6FC3V9JpEdFG/view?usp=drive_link)

---

## 📌 Table of Contents

- [What This Does](#-what-this-does)
- [How It Works](#-how-it-works)
- [Architecture](#-architecture)
- [Obstacle Avoidance Logic](#-obstacle-avoidance-logic)
- [Key Parameters](#-key-parameters)
- [Project Structure](#-project-structure)
- [Build & Run](#-build--run)
- [Waypoints Format](#-waypoints-format)
- [Tuning Guide](#-tuning-guide)
- [Dependencies](#-dependencies)

---

## 🧠 What This Does

This package makes a **TurtleBot3 Waffle** autonomously navigate through a Gazebo environment by:

1. Reading target waypoints from a YAML file
2. Smoothing them into a continuous curve using **cubic spline interpolation**
3. Following that curve in real time using **Model Predictive Control (MPC)**
4. Detecting obstacles with **2D LiDAR** and steering around them
5. Optionally spawning **dynamic moving obstacles** to stress-test avoidance

---

## ⚙️ How It Works

### Step 1 — Waypoint Smoothing (`path_smoother.py`)

Raw waypoints from `waypoints.yaml` are too sparse for smooth robot motion. The node fits a **cubic spline** using arc-length parameterization, then samples it every `5 cm` to produce a dense, smooth path. It publishes this as a `nav_msgs/Path` on `/smooth_path` using **Transient-Local QoS** (latched), so MPC always receives it regardless of node startup order.

### Step 2 — MPC Trajectory Tracking (`mpc_controller.py`)

At every 100ms tick, the MPC solver:
- Finds the closest point on the reference path to the robot's current position
- Predicts the robot's motion **10 steps ahead** (1 second)
- Solves an **SLSQP optimization** to find the best velocity + angular rate commands that minimize:
  - Cross-track error (distance from path)
  - Heading error (angle mismatch)
  - Velocity error (stay near target speed)
  - Control smoothness (avoid jerky commands)
- Publishes the result to `/cmd_vel`

### Step 3 — Obstacle Avoidance (reactive layer)

Before applying MPC output, the controller checks the LiDAR scan:
- If something is within `0.80m` ahead → **slow down gradually**
- If something is within `0.35m` ahead → **enter avoidance mode**

In avoidance mode, the robot stops using MPC and switches to reactive steering until the path is clear again.

### Step 4 — Dynamic Obstacles (`dynamic_obstacle_spawner.py`)

When enabled, this node periodically spawns Gazebo box models in front of the robot at random positions. The LiDAR sees them identically to static walls, so the same avoidance logic handles them automatically.

---

## 🗺️ Architecture

```
waypoints.yaml
      │
      ▼
path_smoother ──────────► /smooth_path  (nav_msgs/Path, latched)
                                │
                                ▼
                       mpc_controller ◄──── /odom       (Odometry)
                                │    ◄──── /scan       (LaserScan)
                                ▼
                           /cmd_vel  (Twist)

obstacle_avoidance ──────► /obstacle_markers  (debug visualization)
dynamic_obstacle_spawner ► Gazebo spawn / delete service
```

---

## 🚧 Obstacle Avoidance Logic

```
Robot following path (MPC active)
          │
          │  front_dist < 0.80 m?
          ▼
    Reduce speed proportionally
    (0% reduction at 0.80m → 90% reduction at 0.35m)
          │
          │  front_dist < 0.35 m?
          ▼
    ┌─ AVOIDANCE MODE ──────────────────────────────┐
    │  1. Compare left_clearance vs right_clearance  │
    │  2. Turn toward the clearer side               │
    │  3. Move forward at 40% max speed              │
    │  4. Keep turning until front is clear          │
    └───────────────────────────────────────────────┘
          │
          │  CTE to path < 0.15 m  AND  front clear?
          ▼
    Re-attach to path → resume MPC
```

Dynamic obstacles are handled **identically** — the LiDAR sees them the same as static walls.

---

## 🔧 Key Parameters

Located in `mpc_nav_proj/mpc_controller.py`:

```python
# MPC Horizon
N  = 10        # prediction steps (1 second lookahead)
DT = 0.1       # time step (seconds)

# Cost Weights
W_CTE    = 10.0  # cross-track error penalty
W_ETHETA = 5.0   # heading error penalty
W_V      = 1.0   # velocity error penalty
W_DELTA  = 0.5   # steering smoothness
W_A      = 0.1   # acceleration smoothness

# Obstacle Distances
OBSTACLE_STOP_DIST = 0.35   # m — hard stop, enter avoidance
OBSTACLE_SLOW_DIST = 0.80   # m — begin speed reduction
FRONT_ANGLE_HALF   = 0.52   # rad (~30°) front detection cone

# Speed Limits
V_MAX     = 0.22   # m/s  (TurtleBot3 Waffle max)
OMEGA_MAX = 2.0    # rad/s
```

---

## 📁 Project Structure

```
mpc_nav_proj_fixed/
├── mpc_nav_proj/
│   ├── mpc_controller.py          # MPC tracker + obstacle avoidance
│   ├── path_smoother.py           # Cubic spline path generator
│   ├── obstacle_avoidance.py      # Debug visualization node
│   └── dynamic_obstacle_spawner.py# Spawns moving obstacles in Gazebo
├── launch/
│   └── mpc_nav.launch.py          # Main launch file
├── waypoints/
│   └── waypoints.yaml             # Target waypoints
├── package.xml
└── setup.py
```

---

## 🚀 Build & Run

### Prerequisites

```bash
# ROS 2 Humble + TurtleBot3 packages
sudo apt install ros-humble-turtlebot3*

# Python dependencies
pip3 install scipy numpy
```

### Build

```bash
# Copy package into your workspace
cp -r mpc_nav_proj_fixed ~/mpc_ws/src/mpc_nav_proj

cd ~/mpc_ws
colcon build --packages-select mpc_nav_proj --symlink-install
source install/setup.bash
```

### Run

**Terminal 1 — Launch Gazebo first, wait for spawn confirmation:**
```bash
export TURTLEBOT3_MODEL=waffle
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
# Wait for: "Spawn status: SpawnEntity: Successfully spawned entity [waffle]"
```

**Terminal 2 — Launch MPC:**
```bash
source ~/mpc_ws/install/setup.bash
export TURTLEBOT3_MODEL=waffle
ros2 launch mpc_nav_proj mpc_nav.launch.py
```

**Terminal 3 — Verify robot is moving:**
```bash
ros2 topic echo /cmd_vel
# You should see linear.x values like 0.17
```

### With Dynamic Obstacles

```bash
ros2 launch mpc_nav_proj mpc_nav.launch.py use_dynamic_obstacles:=true
```

### Custom Waypoints

```bash
ros2 launch mpc_nav_proj mpc_nav.launch.py \
  waypoints_file:=/path/to/your/waypoints.yaml
```

---

## 📍 Waypoints Format

```yaml
# waypoints/waypoints.yaml
waypoints:
  - {x: 0.0, y: 0.0}
  - {x: 1.0, y: 0.5}
  - {x: 2.0, y: 1.0}
  - {x: 1.0, y: 2.0}
  - {x: 0.0, y: 0.0}   # close the loop (optional)
```

Coordinates are in **metres**, relative to the robot's starting position (odom frame).

---

## 🎛️ Tuning Guide

| Problem | What to change |
|---------|---------------|
| Robot still hits walls | Increase `OBSTACLE_STOP_DIST` to `0.45` |
| Robot stops too far from obstacles | Decrease `OBSTACLE_STOP_DIST` to `0.25` |
| Avoidance turns are too wide | Change `OMEGA_MAX * 0.5` → `OMEGA_MAX * 0.3` |
| Path tracking is wobbly | Increase `W_CTE` from `10.0` to `15.0` |
| Robot overshoots waypoints | Increase `W_ETHETA` |
| Robot moves too slowly | Increase `V_MAX` (max `0.26` for Waffle) |

---

## 📦 Dependencies

| Package | Version |
|---------|---------|
| ROS 2 | Humble |
| Gazebo | Classic 11 |
| TurtleBot3 | Humble |
| Python | 3.10 |
| scipy | ≥ 1.7 |
| numpy | ≥ 1.21 |

---

## 👤 Author

**Sunkeerth**
GitHub: [@Sunkeerth](https://github.com/Sunkeerth)

---

## 📄 License

MIT License — free to use, modify, and distribute.
