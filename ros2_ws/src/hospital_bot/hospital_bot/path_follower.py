#!/usr/bin/env python3

import time
import rclpy
import math
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Path

from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult


class PathFollower(BasicNavigator):

    def __init__(self):
        super().__init__('path_follower')

        path_qos = QoSProfile(depth=1)
        self.path = None

        path_qos.reliability = ReliabilityPolicy.RELIABLE
        path_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL

        self.path_sub = self.create_subscription(
            Path,
            '/planned_path',
            self.path_callback,
            path_qos
        )
        self.cmd_pub = self.create_publisher(
            Twist,
            '/cmd_vel',
            10
        )

        self.get_logger().info(
            'Path follower ready.'
        )

    def path_callback(self, msg):

        self.path = msg

        self.get_logger().info(
            f'Received path with {len(self.path.poses)} points.'
        )


def main(args=None):

    rclpy.init(args=args)

    node = PathFollower()
    initial_pose = PoseStamped()
    initial_pose.header.frame_id = 'map'
    initial_pose.header.stamp = node.get_clock().now().to_msg()
    initial_pose.pose.position.x = 0.0
    initial_pose.pose.position.y =0.0
    initial_pose.pose.orientation.z = 0.0
    initial_pose.pose.orientation.w = 1.0
    node.setInitialPose(initial_pose)
    node.waitUntilNav2Active(navigator='controller_server')

    try:
        while(True):
            

            while(node.path == None):
                rclpy.spin_once(node)
            new_path = Path()
            new_path.header = node.path.header
            poses = node.path.poses
            # smoothed_path = node.smoothPath(node.path)
            for index in range(len(poses)-1):
                distance = math.hypot(poses[index + 1].pose.position.x - poses[index].pose.position.x,poses[index + 1].pose.position.y - poses[index].pose.position.y)
                steps = max(1, int(distance / 0.05))
                for step in range(steps):
                    t = step /steps
                    x = poses[index].pose.position.x + t * (poses[index + 1].pose.position.x - poses[index].pose.position.x)
                    y = poses[index].pose.position.y + t * (poses[index + 1].pose.position.y - poses[index].pose.position.y)
                    p = PoseStamped()
                    p.header = node.path.header            # same frame_id ('map') and stamp
                    p.pose.position.x = x
                    p.pose.position.y = y
                    p.pose.orientation.w = 1.0
                    new_path.poses.append(p)

            new_path.poses.append(poses[-1])

            node.get_logger().info(
            f'Updated path with {len(new_path.poses)} points.'
            )
            node.path =None
            node.followPath(new_path)
            feedback = node.getFeedback()
         
            distance_to_goal = None
            
            timing = time.time()
            while not node.isTaskComplete():
                feedback = node.getFeedback()
                if(feedback != None):
                    if distance_to_goal == None:
                        distance_to_goal = feedback.distance_to_goal
                    if(distance_to_goal - feedback.distance_to_goal > 0.05):
                        timing = time.time()
                        distance_to_goal = feedback.distance_to_goal
                    if time.time() - timing > 15:
                        node.cancelTask()
                        break


            result = node.getResult()
            if result == TaskResult.SUCCEEDED:
                print('Goal succeeded!')
            elif result == TaskResult.CANCELED:
                print('Goal was canceled!')
            elif result == TaskResult.FAILED:
                print('Goal failed!')
    

    except KeyboardInterrupt:
        pass

    finally:

        node.cancelTask()
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()