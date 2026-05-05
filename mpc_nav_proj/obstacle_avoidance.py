#!/usr/bin/env python3
"""
Obstacle Avoidance Helper (used by mpc_controller.py)

This module publishes a processed obstacle map on /obstacle_map
and exposes helper functions for scan analysis.
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA

import math
import numpy as np


# Thresholds (must match mpc_controller.py)
OBSTACLE_STOP_DIST  = 0.35
OBSTACLE_SLOW_DIST  = 0.80
FRONT_ANGLE_HALF    = 0.52    # ~30 degrees


class ObstacleVisualizer(Node):
    """
    Subscribes to /scan and publishes coloured obstacle markers in RViz.
    - RED   = within stop distance (danger)
    - ORANGE = within slow distance (caution)
    - GREEN  = clear
    """

    def __init__(self):
        super().__init__('obstacle_visualizer')
        self.create_subscription(LaserScan, '/scan', self._scan_cb, 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/obstacle_markers', 10)
        self.get_logger().info('Obstacle visualizer ready.')

    def _scan_cb(self, msg):
        markers = MarkerArray()

        # Delete old markers
        del_m = Marker()
        del_m.action = Marker.DELETEALL
        markers.markers.append(del_m)

        for i, r in enumerate(msg.ranges):
            if r == 0.0 or math.isnan(r) or math.isinf(r):
                continue
            if r > OBSTACLE_SLOW_DIST * 1.5:
                continue   # too far to care about

            angle = msg.angle_min + i * msg.angle_increment

            # Point in robot frame → map frame needs TF (use robot frame here)
            px = r * math.cos(angle)
            py = r * math.sin(angle)

            m = Marker()
            m.header.frame_id = 'base_link'
            m.header.stamp    = msg.header.stamp
            m.ns              = 'obstacles'
            m.id              = i
            m.type            = Marker.SPHERE
            m.action          = Marker.ADD
            m.pose.position.x = px
            m.pose.position.y = py
            m.pose.position.z = 0.05
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 0.06

            in_front = abs(angle) <= FRONT_ANGLE_HALF
            if r < OBSTACLE_STOP_DIST and in_front:
                m.color = ColorRGBA(r=1.0, g=0.0, b=0.0, a=0.9)
            elif r < OBSTACLE_SLOW_DIST and in_front:
                m.color = ColorRGBA(r=1.0, g=0.5, b=0.0, a=0.7)
            else:
                m.color = ColorRGBA(r=0.0, g=0.8, b=0.0, a=0.4)

            markers.markers.append(m)

        self.marker_pub.publish(markers)


def get_obstacle_info(scan_ranges, angle_min, angle_inc):
    """
    Returns dict with:
      front_dist  – minimum distance in front cone
      left_dist   – minimum distance on left side
      right_dist  – minimum distance on right side
      left_clear  – mean clearance on left
      right_clear – mean clearance on right
      blocked     – True if front_dist < OBSTACLE_STOP_DIST
    """
    front, left, right = [], [], []
    for i, r in enumerate(scan_ranges):
        if r == 0.0 or math.isnan(r) or math.isinf(r):
            continue
        angle = angle_min + i * angle_inc
        if abs(angle) <= FRONT_ANGLE_HALF:
            front.append(r)
        elif 0 < angle <= math.pi / 2:
            left.append(r)
        elif -math.pi / 2 <= angle < 0:
            right.append(r)

    front_dist  = min(front)         if front  else 999.0
    left_dist   = min(left)          if left   else 999.0
    right_dist  = min(right)         if right  else 999.0
    left_clear  = float(np.mean(left))  if left   else 999.0
    right_clear = float(np.mean(right)) if right  else 999.0

    return {
        'front_dist':  front_dist,
        'left_dist':   left_dist,
        'right_dist':  right_dist,
        'left_clear':  left_clear,
        'right_clear': right_clear,
        'blocked':     front_dist < OBSTACLE_STOP_DIST,
    }


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleVisualizer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
