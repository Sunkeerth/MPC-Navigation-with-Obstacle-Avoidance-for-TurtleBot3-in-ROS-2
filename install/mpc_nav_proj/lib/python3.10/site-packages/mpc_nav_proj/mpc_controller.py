#!/usr/bin/env python3
"""
MPC Trajectory Tracker with Obstacle Avoidance - FIXED

Fix: Subscribes to /smooth_path with TRANSIENT_LOCAL QoS so it gets
     the path even if path_smoother published before this node started.
     Also logs clearly when path/odom are missing.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import Float64MultiArray

import numpy as np
from scipy.optimize import minimize
import math

# ─────────────────────────── MPC Parameters ────────────────────────────────
N  = 10
DT = 0.1

W_CTE    = 10.0
W_ETHETA = 5.0
W_V      = 1.0
W_DELTA  = 0.5
W_A      = 0.1

V_MAX       = 0.22
V_MIN       = 0.0
OMEGA_MAX   = 2.0
OMEGA_MIN   = -2.0

OBSTACLE_STOP_DIST  = 0.35
OBSTACLE_SLOW_DIST  = 0.80
FRONT_ANGLE_HALF    = 0.52
SIDE_CLEAR_ANGLE    = 1.20
REATTACH_DIST       = 0.15

# Latched QoS – matches path_smoother publisher
LATCHED_QOS = QoSProfile(
    depth=1,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    reliability=ReliabilityPolicy.RELIABLE,
    history=HistoryPolicy.KEEP_LAST,
)


class RobotState:
    def __init__(self, x=0.0, y=0.0, theta=0.0, v=0.0):
        self.x = x; self.y = y; self.theta = theta; self.v = v


def normalize_angle(a):
    while a >  math.pi: a -= 2 * math.pi
    while a < -math.pi: a += 2 * math.pi
    return a


def unicycle_step(state, v, omega, dt=DT):
    return RobotState(
        state.x     + v * math.cos(state.theta) * dt,
        state.y     + v * math.sin(state.theta) * dt,
        normalize_angle(state.theta + omega * dt),
        v,
    )


class MPCController(Node):

    def __init__(self):
        super().__init__('mpc_controller')

        self.state          = RobotState()
        self.ref_path       = []
        self.path_idx       = 0
        self.scan_ranges    = []
        self.scan_angle_min = 0.0
        self.scan_angle_inc = 0.0
        self.avoidance_mode = False
        self.avoidance_dir  = 0.0
        self.goal_reached   = False
        self.odom_received  = False   # NEW: track odom
        self._warn_count    = 0

        self.cmd_pub  = self.create_publisher(Twist,       '/cmd_vel',      10)
        self.path_pub = self.create_publisher(Path,        '/mpc/ref_path', 10)
        self.viz_pub  = self.create_publisher(MarkerArray, '/mpc/debug',    10)

        self.create_subscription(Odometry,  '/odom',  self._odom_cb,  10)
        self.create_subscription(LaserScan, '/scan',  self._scan_cb,  10)
        self.create_subscription(Float64MultiArray, '/waypoints',
                                 self._waypoints_cb, 10)

        # FIXED: use TRANSIENT_LOCAL QoS so we get the path even if
        # path_smoother already published it before we started
        self.create_subscription(Path, '/smooth_path',
                                 self._smooth_path_cb, LATCHED_QOS)

        self.timer = self.create_timer(DT, self._control_loop)
        self.get_logger().info('MPC Controller ready (latched /smooth_path QoS).')

    # ═══════════════ Callbacks ═══════════════════════════════════════════════

    def _odom_cb(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.state = RobotState(p.x, p.y, math.atan2(siny, cosy),
                                msg.twist.twist.linear.x)
        self.odom_received = True

    def _scan_cb(self, msg):
        self.scan_ranges    = list(msg.ranges)
        self.scan_angle_min = msg.angle_min
        self.scan_angle_inc = msg.angle_increment

    def _waypoints_cb(self, msg):
        data = msg.data
        pts  = [(data[i], data[i+1]) for i in range(0, len(data)-1, 2)]
        self._build_path_from_points(pts)

    def _smooth_path_cb(self, msg):
        if not msg.poses:
            return
        pts = [(ps.pose.position.x, ps.pose.position.y) for ps in msg.poses]
        self._build_path_from_points(pts)
        self.get_logger().info(f'Got smooth path: {len(pts)} pts')

    def _build_path_from_points(self, pts):
        if len(pts) < 2:
            return
        path = []
        for i in range(len(pts)):
            if i < len(pts) - 1:
                yaw = math.atan2(pts[i+1][1]-pts[i][1], pts[i+1][0]-pts[i][0])
            else:
                yaw = path[-1][2] if path else 0.0
            path.append((pts[i][0], pts[i][1], yaw))
        self.ref_path     = path
        self.path_idx     = 0
        self.goal_reached = False
        self._publish_path(path)

    # ═══════════════ Main Control Loop ═══════════════════════════════════════

    def _control_loop(self):
        # Guard: wait for both path and odom
        if not self.ref_path:
            self._warn_count += 1
            if self._warn_count % 20 == 1:   # log every 2 s
                self.get_logger().warn('Waiting for /smooth_path ...')
            self._stop()
            return

        if not self.odom_received:
            self._warn_count += 1
            if self._warn_count % 20 == 1:
                self.get_logger().warn('Waiting for /odom (is Gazebo running?) ...')
            self._stop()
            return

        if self.goal_reached:
            self._stop()
            return

        self.path_idx = self._find_closest_idx(self.state, self.path_idx)

        gx, gy, _ = self.ref_path[-1]
        if math.hypot(self.state.x - gx, self.state.y - gy) < 0.15:
            self.get_logger().info('Goal reached!')
            self.goal_reached = True
            self._stop()
            return

        front_dist, left_clear, right_clear = self._analyze_scan()

        if front_dist < OBSTACLE_STOP_DIST and not self.avoidance_mode:
            self.avoidance_dir  = 1.0 if left_clear > right_clear else -1.0
            self.avoidance_mode = True
            self.get_logger().warn(
                f'Obstacle {front_dist:.2f}m – avoiding '
                f'{"left" if self.avoidance_dir>0 else "right"}')

        if self.avoidance_mode:
            px, py, _ = self.ref_path[self.path_idx]
            if (math.hypot(self.state.x-px, self.state.y-py) < REATTACH_DIST
                    and front_dist > OBSTACLE_SLOW_DIST):
                self.avoidance_mode = False
                self.get_logger().info('Re-attached to path.')

        if self.avoidance_mode:
            v, omega = self._avoidance_control(front_dist, left_clear, right_clear)
        else:
            v, omega = self._mpc_solve()
            if front_dist < OBSTACLE_SLOW_DIST:
                factor = max(0.1, (front_dist - OBSTACLE_STOP_DIST) /
                             (OBSTACLE_SLOW_DIST - OBSTACLE_STOP_DIST))
                v *= factor

        cmd = Twist()
        cmd.linear.x  = float(np.clip(v,     V_MIN,    V_MAX))
        cmd.angular.z = float(np.clip(omega, OMEGA_MIN, OMEGA_MAX))
        self.cmd_pub.publish(cmd)

    # ═══════════════ MPC Solver ══════════════════════════════════════════════

    def _mpc_solve(self):
        idx   = self.path_idx
        state = self.state
        ref   = [self.ref_path[min(idx+k, len(self.ref_path)-1)] for k in range(N+1)]

        def cost(u):
            v_seq = u[0::2]; w_seq = u[1::2]
            s = RobotState(state.x, state.y, state.theta, state.v)
            total = 0.0
            for k in range(N):
                rx, ry, ryaw = ref[k]
                cte    = (s.x-rx)*math.sin(ryaw) - (s.y-ry)*math.cos(ryaw)
                etheta = normalize_angle(s.theta - ryaw)
                ev     = s.v - V_MAX * 0.8
                total += W_CTE*cte**2 + W_ETHETA*etheta**2 + W_V*ev**2
                if k > 0:
                    total += W_DELTA*(w_seq[k]-w_seq[k-1])**2
                    total += W_A   *(v_seq[k]-v_seq[k-1])**2
                s = unicycle_step(s, v_seq[k], w_seq[k])
            return total

        u0     = np.array([self.state.v, 0.0] * N)
        bounds = [(V_MIN, V_MAX), (OMEGA_MIN, OMEGA_MAX)] * N
        res    = minimize(cost, u0, method='SLSQP', bounds=bounds,
                          options={'maxiter': 50, 'ftol': 1e-4})
        return float(res.x[0]), float(res.x[1])

    # ═══════════════ Obstacle Avoidance ══════════════════════════════════════

    def _analyze_scan(self):
        if not self.scan_ranges:
            return 999.0, 999.0, 999.0
        front = []; left = []; right = []
        for i, r in enumerate(self.scan_ranges):
            if r == 0.0 or math.isnan(r) or math.isinf(r):
                continue
            angle = self.scan_angle_min + i * self.scan_angle_inc
            if abs(angle) <= FRONT_ANGLE_HALF:
                front.append(r)
            elif 0 < angle <= SIDE_CLEAR_ANGLE:
                left.append(r)
            elif -SIDE_CLEAR_ANGLE <= angle < 0:
                right.append(r)
        return (min(front)       if front  else 999.0,
                float(np.mean(left))  if left   else 999.0,
                float(np.mean(right)) if right  else 999.0)

    def _avoidance_control(self, front_dist, left_clear, right_clear):
        v = V_MAX * 0.4
        if self.avoidance_dir > 0 and left_clear  < OBSTACLE_STOP_DIST * 1.5:
            self.avoidance_dir = -1.0
        elif self.avoidance_dir < 0 and right_clear < OBSTACLE_STOP_DIST * 1.5:
            self.avoidance_dir =  1.0
        if front_dist < OBSTACLE_STOP_DIST:
            return 0.0, self.avoidance_dir * OMEGA_MAX * 0.6
        return v, self.avoidance_dir * OMEGA_MAX * 0.5

    # ═══════════════ Helpers ═════════════════════════════════════════════════

    def _find_closest_idx(self, state, start_idx):
        best_d = 1e9; best_idx = start_idx
        for i in range(start_idx, min(start_idx+30, len(self.ref_path))):
            d = math.hypot(state.x-self.ref_path[i][0], state.y-self.ref_path[i][1])
            if d < best_d:
                best_d = d; best_idx = i
        return best_idx

    def _stop(self):
        self.cmd_pub.publish(Twist())

    def _publish_path(self, path):
        msg = Path()
        msg.header.frame_id = 'odom'
        msg.header.stamp    = self.get_clock().now().to_msg()
        for x, y, yaw in path:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x = x; ps.pose.position.y = y
            ps.pose.orientation.z = math.sin(yaw/2)
            ps.pose.orientation.w = math.cos(yaw/2)
            msg.poses.append(ps)
        self.path_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(MPCController())


if __name__ == '__main__':
    main()