#!/usr/bin/env python3
"""
Path Smoother Node - FIXED (transient-local QoS + re-publish timer)
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float64MultiArray

import numpy as np
from scipy.interpolate import CubicSpline
import math
import os
import yaml

# Latched QoS: last message is cached and sent to any late subscriber
LATCHED_QOS = QoSProfile(
    depth=1,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    reliability=ReliabilityPolicy.RELIABLE,
    history=HistoryPolicy.KEEP_LAST,
)


class PathSmoother(Node):

    def __init__(self):
        super().__init__('path_smoother')

        self.declare_parameter('waypoints_file', '')
        self.declare_parameter('resolution', 0.05)

        self.resolution  = self.get_parameter('resolution').value
        self._cached_pts = []

        # TRANSIENT_LOCAL publisher – late subscribers always get the path
        self.path_pub = self.create_publisher(Path, '/smooth_path', LATCHED_QOS)

        self.create_subscription(Float64MultiArray, '/waypoints',
                                 self._waypoints_cb, 10)

        wp_file = self.get_parameter('waypoints_file').value
        if wp_file and os.path.exists(wp_file):
            self._load_and_publish(wp_file)
        else:
            self._use_default_waypoints()

        # Re-publish every 2 s so MPC always gets path even after restart
        self.create_timer(2.0, self._republish)

        self.get_logger().info('Path smoother ready (latched QoS + 2s re-publish).')

    def _republish(self):
        if self._cached_pts:
            self._publish(self._cached_pts)

    def _use_default_waypoints(self):
        raw = [
            (0.0,  0.0),
            (1.0,  0.0),
            (2.0,  0.5),
            (2.5,  1.5),
            (2.0,  2.5),
            (1.0,  3.0),
            (0.0,  2.5),
            (-0.5, 1.5),
            (0.0,  0.5),
            (0.0,  0.0),
        ]
        self._publish(self._smooth(raw))

    def _waypoints_cb(self, msg):
        data = list(msg.data)
        pts  = [(data[i], data[i+1]) for i in range(0, len(data)-1, 2)]
        self._publish(self._smooth(pts))

    def _load_and_publish(self, path):
        with open(path, 'r') as f:
            data = yaml.safe_load(f)
        pts = [(p['x'], p['y']) for p in data['waypoints']]
        self._publish(self._smooth(pts))

    def _smooth(self, raw_pts):
        if len(raw_pts) < 3:
            return raw_pts
        xs = [p[0] for p in raw_pts]
        ys = [p[1] for p in raw_pts]
        t  = [0.0]
        for i in range(1, len(raw_pts)):
            t.append(t[-1] + math.hypot(xs[i]-xs[i-1], ys[i]-ys[i-1]))
        t  = np.array(t)
        _, ui = np.unique(t, return_index=True)
        t  = t[ui];  xs = np.array(xs)[ui];  ys = np.array(ys)[ui]
        cs_x = CubicSpline(t, xs)
        cs_y = CubicSpline(t, ys)
        td   = np.arange(0, t[-1], self.resolution)
        return list(zip(cs_x(td).tolist(), cs_y(td).tolist()))

    def _publish(self, pts):
        self._cached_pts = pts
        msg = Path()
        msg.header.frame_id = 'odom'
        msg.header.stamp    = self.get_clock().now().to_msg()
        for i, (x, y) in enumerate(pts):
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x = x
            ps.pose.position.y = y
            if i < len(pts) - 1:
                yaw = math.atan2(pts[i+1][1]-y, pts[i+1][0]-x)
            else:
                yaw = 0.0
            ps.pose.orientation.z = math.sin(yaw / 2)
            ps.pose.orientation.w = math.cos(yaw / 2)
            msg.poses.append(ps)
        self.path_pub.publish(msg)
        self.get_logger().info(f'Published smooth path: {len(pts)} pts.')


def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(PathSmoother())


if __name__ == '__main__':
    main()