#!/usr/bin/env python3

import sys
import rclpy
from rclpy.node import Node
from gazebo_msgs.srv import SpawnEntity


SDF_TEMPLATE = """<?xml version="1.0"?>
<sdf version="1.6">
  <model name="{name}">
    <static>true</static>
    <link name="link">
      <collision name="collision">
        <geometry><box><size>0.7 0.7 0.7</size></box></geometry>
      </collision>
      <visual name="visual">
        <geometry><box><size>0.7 0.7 0.7</size></box></geometry>
        <material>
          <ambient>1 0 0 1</ambient>
          <diffuse>1 0 0 1</diffuse>
        </material>
      </visual>
    </link>
  </model>
</sdf>"""


def main():
    if len(sys.argv) < 3:
        print('Usage: python3 spawn_obstacle.py <x> <y> [name]')
        print('Example: python3 spawn_obstacle.py 2.0 1.5')
        print('Example: python3 spawn_obstacle.py 2.0 1.5 box2')
        sys.exit(1)

    x = float(sys.argv[1])
    y = float(sys.argv[2])
    name = sys.argv[3] if len(sys.argv) > 3 else 'obstacle_box'

    rclpy.init()
    node = Node('spawn_obstacle')
    client = node.create_client(SpawnEntity, '/spawn_entity')

    print('Waiting for /spawn_entity service...')
    client.wait_for_service()

    request = SpawnEntity.Request()
    request.name = name
    request.xml = SDF_TEMPLATE.format(name=name)
    request.initial_pose.position.x = x
    request.initial_pose.position.y = y
    request.initial_pose.position.z = 0.25

    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future)

    result = future.result()
    if result.success:
        print(f'Spawned "{name}" at x={x}, y={y}')
    else:
        print(f'Failed: {result.status_message}')

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
