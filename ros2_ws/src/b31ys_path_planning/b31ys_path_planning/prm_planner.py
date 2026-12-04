#!/usr/bin/env python3
import math

import numpy as np
import traceback

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
)
from tf2_ros import Buffer, TransformListener, TransformException
import rclpy

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path

from b31ys_path_planning.prm_core import PRMCore


class PRMPlanner(Node):

    def __init__(self):

        super().__init__('prm_planner')

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # -----------------------------------------------------
        # Parameters
        # -----------------------------------------------------

        self.declare_parameter(
            'num_samples',
            400
        )

        self.declare_parameter(
            'k_neighbours',
            12
        )

        self.declare_parameter(
            'random_seed',
            42
        )

        self.declare_parameter(
            'robot_radius',
            0.18
        )

        self.num_samples = (
            self.get_parameter('num_samples')
            .get_parameter_value()
            .integer_value
        )

        self.k_neighbours = (
            self.get_parameter('k_neighbours')
            .get_parameter_value()
            .integer_value
        )

        self.random_seed = (
            self.get_parameter('random_seed')
            .get_parameter_value()
            .integer_value
        )

        self.robot_radius = (
            self.get_parameter('robot_radius')
            .get_parameter_value()
            .double_value
        )

        # Robot starts at the map origin used by the assignment.
        self.start = (
            0.0,
            0.0
        )
        
        # Map information
        self.width = None
        self.height = None
        self.resolution = None
        self.origin = None
        self.occupancy = None

        # -----------------------------------------------------
        # QoS
        # -----------------------------------------------------

        map_qos = QoSProfile(depth=1)
        goal_qos = QoSProfile(depth=10)

        map_qos.reliability = (
            ReliabilityPolicy.RELIABLE
        )

        map_qos.durability = (
            DurabilityPolicy.TRANSIENT_LOCAL
        )

        path_qos = QoSProfile(depth=1)

        path_qos.reliability = (
            ReliabilityPolicy.RELIABLE
        )

        path_qos.durability = (
            DurabilityPolicy.TRANSIENT_LOCAL
        )

        # -----------------------------------------------------
        # Publishers
        # -----------------------------------------------------

        self.path_pub = self.create_publisher(
            Path,
            '/planned_path',
            path_qos
        )

        self.start_pub = self.create_publisher(
            PoseStamped,
            '/prm_start',
            path_qos
        )

        self.goal_pub = self.create_publisher(
            PoseStamped,
            '/prm_goal',
            path_qos
        )

        # -----------------------------------------------------
        # Map
        # -----------------------------------------------------

        self.map_sub = self.create_subscription(
            OccupancyGrid,
            '/map',
            self.map_callback,
            map_qos
        )
        
        self.goal_pose = self.create_subscription(
            PoseStamped,
            '/goal_pose',
            self.goal_callback,
            goal_qos
        )

        self.get_logger().info(
            'PRM planner ready.'
        )

        self.get_logger().info(
            'Waiting for map...'
        )

    def publish_pose(
        self,
        publisher,
        position
    ):

        msg = PoseStamped()

        msg.header.stamp = (
            self.get_clock().now().to_msg()
        )

        msg.header.frame_id = 'map'

        msg.pose.position.x = float(
            position[0]
        )

        msg.pose.position.y = float(
            position[1]
        )

        msg.pose.position.z = 0.0

        msg.pose.orientation.w = 1.0

        publisher.publish(msg)

    # =========================================================

    def publish_path(
        self,
        path_points
    ):

        msg = Path()

        msg.header.stamp = (
            self.get_clock().now().to_msg()
        )

        msg.header.frame_id = 'map'

        for x, y in path_points:

            pose = PoseStamped()

            pose.header = msg.header

            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            pose.pose.position.z = 0.0

            pose.pose.orientation.w = 1.0

            msg.poses.append(pose)

        self.path_pub.publish(msg)

        self.get_logger().info(
            f'Published path with '
            f'{len(msg.poses)} points.'
        )

    # =========================================================

    def map_callback(
        self,
        msg
    ):

        self.get_logger().info(
            'Map received.'
        )

        self.width = msg.info.width
        self.height = msg.info.height

        self.resolution = msg.info.resolution

        self.origin = (
            msg.info.origin.position.x,
            msg.info.origin.position.y
        )

        self.occupancy = np.array(
            msg.data,
            dtype=np.int16
        ).reshape(
            (
                self.height,
                self.width
            )
        )

    def goal_callback(self, msg: PoseStamped):
        self.get_logger().info(
            f'Received new goal: {msg.pose.position.x}, {msg.pose.position.y}'
        )
        
        if self.occupancy is None:
            self.get_logger().error(
                'No map received yet.'
            )
            return
        
        # -----------------------------------------------------
        # Current robot pose
        # -----------------------------------------------------

        try:

            tf = self.tf_buffer.lookup_transform(
                'map',
                'base_link',
                rclpy.time.Time()
            )

        except TransformException:
            self.get_logger().error(
                'Failed to get transform from map to base_link.'
            )
            return

        robot_x = tf.transform.translation.x
        robot_y = tf.transform.translation.y

        self.start = (
            robot_x,
            robot_y
        )

        self.goal = (
            msg.pose.position.x,
            msg.pose.position.y
        )


        self.get_logger().info(
            f'Start: '
            f'({self.start[0]:.2f}, '
            f'{self.start[1]:.2f})'
        )

        self.get_logger().info(
            f'Goal: '
            f'({self.goal[0]:.2f}, '
            f'{self.goal[1]:.2f})'
        )

        self.get_logger().info(
            f'PRM samples: {self.num_samples}'
        )

        self.get_logger().info(
            f'k-neighbours: {self.k_neighbours}'
        )

        self.get_logger().info(
            f'Random seed: {self.random_seed}'
        )

        self.get_logger().info(
            f'Robot radius: '
            f'{self.robot_radius:.2f} m'
        )

        self.publish_pose(
            self.start_pub,
            self.start
        )

        self.publish_pose(
            self.goal_pub,
            self.goal
        )

        # -----------------------------------------------------
        # Student PRM implementation
        # -----------------------------------------------------

        prm = PRMCore(
            occupancy=self.occupancy,
            resolution=self.resolution,
            origin=self.origin,
            robot_radius=self.robot_radius
        )

        self.get_logger().info(
            'Running PRM...'
        )

        try:

            path = prm.plan(
                start=self.start,
                goal=self.goal,
                num_samples=self.num_samples,
                k_neighbours=self.k_neighbours,
                seed=self.random_seed
            )

        except NotImplementedError as exc:

            self.get_logger().warning(
                str(exc)
            )

            self.get_logger().warning(
                'PRM has not yet been implemented.'
            )

            return

        except Exception as exc:

            self.get_logger().error(
                f'PRM failed with exception: {exc}'
            )
            self.get_logger().error(traceback.format_exc())

            return

        if not path:

            self.get_logger().warning(
                'No path found.'
            )

            return

        self.get_logger().info(
            '===================================='
        )

        self.get_logger().info(
            f'PATH FOUND: {len(path)} points'
        )

        self.get_logger().info(
            '===================================='
        )

        self.publish_path(path)

def main(args=None):

    rclpy.init(args=args)

    node = PRMPlanner()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()




