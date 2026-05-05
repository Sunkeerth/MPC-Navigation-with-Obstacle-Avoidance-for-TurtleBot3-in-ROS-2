#!/usr/bin/env python3
"""
Dynamic Obstacle Spawner
Randomly spawns and despawns box obstacles in Gazebo in front of the robot
to test dynamic obstacle avoidance.
"""

import rclpy
from rclpy.node import Node
from gazebo_msgs.srv import SpawnEntity, DeleteEntity
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Pose

import math
import random
import time


OBSTACLE_SDF = """
<sdf version='1.6'>
  <model name='{name}'>
    <static>true</static>
    <link name='link'>
      <collision name='col'>
        <geometry><box><size>0.3 0.3 0.5</size></box></geometry>
      </collision>
      <visual name='vis'>
        <geometry><box><size>0.3 0.3 0.5</size></box></geometry>
        <material>
          <ambient>1 0.3 0 1</ambient>
          <diffuse>1 0.3 0 1</diffuse>
        </material>
      </visual>
    </link>
  </model>
</sdf>
"""


class DynamicObstacleSpawner(Node):

    def __init__(self):
        super().__init__('dynamic_obstacle_spawner')

        self.declare_parameter('spawn_interval',   8.0)   # s between spawns
        self.declare_parameter('despawn_delay',    5.0)   # s obstacle stays
        self.declare_parameter('spawn_dist',       1.2)   # m ahead of robot
        self.declare_parameter('lateral_spread',   0.3)   # max lateral offset

        self.spawn_interval  = self.get_parameter('spawn_interval').value
        self.despawn_delay   = self.get_parameter('despawn_delay').value
        self.spawn_dist      = self.get_parameter('spawn_dist').value
        self.lateral_spread  = self.get_parameter('lateral_spread').value

        self.robot_x     = 0.0
        self.robot_y     = 0.0
        self.robot_theta = 0.0
        self.obstacle_counter = 0
        self.active_obstacles = []   # list of (name, spawn_time)

        self.create_subscription(Odometry, '/odom', self._odom_cb, 10)

        self.spawn_client  = self.create_client(SpawnEntity,  '/spawn_entity')
        self.delete_client = self.create_client(DeleteEntity, '/delete_entity')

        self.create_timer(self.spawn_interval, self._spawn_obstacle)
        self.create_timer(1.0,                 self._cleanup_obstacles)

        self.get_logger().info('Dynamic obstacle spawner ready.')

    def _odom_cb(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.robot_x = p.x
        self.robot_y = p.y
        siny  = 2.0 * (q.w * q.z + q.x * q.y)
        cosy  = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.robot_theta = math.atan2(siny, cosy)

    def _spawn_obstacle(self):
        if not self.spawn_client.service_is_ready():
            return

        # Position: spawn_dist ahead + random lateral offset
        lateral = random.uniform(-self.lateral_spread, self.lateral_spread)
        ox = (self.robot_x
              + self.spawn_dist * math.cos(self.robot_theta)
              - lateral        * math.sin(self.robot_theta))
        oy = (self.robot_y
              + self.spawn_dist * math.sin(self.robot_theta)
              + lateral        * math.cos(self.robot_theta))

        name = f'dyn_obstacle_{self.obstacle_counter}'
        self.obstacle_counter += 1

        pose       = Pose()
        pose.position.x = ox
        pose.position.y = oy
        pose.position.z = 0.25
        pose.orientation.w = 1.0

        req          = SpawnEntity.Request()
        req.name     = name
        req.xml      = OBSTACLE_SDF.format(name=name)
        req.initial_pose = pose

        future = self.spawn_client.call_async(req)
        future.add_done_callback(
            lambda f: self.get_logger().info(
                f'Spawned {name} at ({ox:.2f},{oy:.2f})'))

        self.active_obstacles.append((name, time.time()))

    def _cleanup_obstacles(self):
        if not self.delete_client.service_is_ready():
            return

        now = time.time()
        to_delete = [(n, t) for n, t in self.active_obstacles
                     if now - t > self.despawn_delay]

        for name, _ in to_delete:
            req      = DeleteEntity.Request()
            req.name = name
            future   = self.delete_client.call_async(req)
            future.add_done_callback(
                lambda f, n=name: self.get_logger().info(f'Deleted {n}'))
            self.active_obstacles.remove((name, _))


def main(args=None):
    rclpy.init(args=args)
    node = DynamicObstacleSpawner()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
