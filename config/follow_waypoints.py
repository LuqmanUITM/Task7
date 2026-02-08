#!/usr/bin/env python3

import sys
import yaml
import math
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped


class WaypointFollower(Node):
    def __init__(self, waypoints):
        super().__init__('waypoint_follower')
        self.waypoints = waypoints
        self.current_index = 0
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        self.get_logger().info('Waiting for navigate_to_pose action server...')
        self.client.wait_for_server()
        self.get_logger().info('Action server available.')
        self.goal_handle = None
        self.close_timer = None
        self.pose_sub = self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self.pose_callback, 10)
        self.send_next_waypoint()

    def send_next_waypoint(self):
        if self.current_index >= len(self.waypoints):
            self.get_logger().info('All waypoints completed!')
            rclpy.shutdown()
            return

        wp = self.waypoints[self.current_index]
        self.get_logger().info(
            f'Sending waypoint {self.current_index + 1}/{len(self.waypoints)}: '
            f'x={wp["x"]}, y={wp["y"]}, theta={wp["theta"]}'
        )

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = PoseStamped()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = wp['x']
        goal_msg.pose.pose.position.y = wp['y']
        goal_msg.pose.pose.position.z = 0.0

        # Convert theta (yaw) to quaternion
        goal_msg.pose.pose.orientation.z = math.sin(wp['theta'] / 2.0)
        goal_msg.pose.pose.orientation.w = math.cos(wp['theta'] / 2.0)

        send_goal_future = self.client.send_goal_async(goal_msg)
        send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
            goal_handle = future.result()
            if not goal_handle.accepted:
                self.get_logger().warn('Goal rejected!')
                self.current_index += 1
                self.send_next_waypoint()
                return

            self.goal_handle = goal_handle
            self.get_logger().info('Goal accepted, waiting for result...')
            result_future = goal_handle.get_result_async()
            result_future.add_done_callback(self.result_callback)

    def result_callback(self, future):
            status = future.result().status
            if status == GoalStatus.STATUS_CANCELED:
                return

            if status == GoalStatus.STATUS_SUCCEEDED:
                self.get_logger().info(f'Waypoint {self.current_index + 1} reached!')
            else:
                self.get_logger().warn(f'Waypoint {self.current_index + 1} failed with status: {status}')

            self.current_index += 1
            self.send_next_waypoint()

    def pose_callback(self, msg):
            if self.current_index >= len(self.waypoints) or self.close_timer is not None:
                return

            wp = self.waypoints[self.current_index]
            dx = msg.pose.pose.position.x - wp['x']
            dy = msg.pose.pose.position.y - wp['y']
            dist = math.sqrt(dx * dx + dy * dy)

            if dist < 0.3:
                self.get_logger().info(
                    f'Within 0.3m of waypoint {self.current_index + 1} (dist={dist:.2f}), '
                    f'waiting 3 seconds then moving on...'
                )
                self.close_timer = self.create_timer(3.0, self.skip_to_next)

    def skip_to_next(self):
            self.close_timer.cancel()
            self.close_timer = None

            if self.goal_handle is not None:
                self.get_logger().info(f'Cancelling waypoint {self.current_index + 1}, moving to next.')
                self.goal_handle.cancel_goal_async()
                self.goal_handle = None

            self.current_index += 1
            self.delay_timer = self.create_timer(1.0, self._send_after_delay)

    def _send_after_delay(self):
        self.delay_timer.cancel()
        self.delay_timer = None
        self.send_next_waypoint()


def main():
    if len(sys.argv) < 2:
        print('Usage: python3 follow_waypoints.py <path_to_waypoints.yaml>')
        sys.exit(1)

    with open(sys.argv[1], 'r') as f:
        data = yaml.safe_load(f)

    waypoints = data['waypoints']
    print(f'Loaded {len(waypoints)} waypoints.')

    rclpy.init()
    node = WaypointFollower(waypoints)
    rclpy.spin(node)


if __name__ == '__main__':
    main()
