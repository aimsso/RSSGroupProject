#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy
)

from nav_msgs.msg import OccupancyGrid, Path
from geometry_msgs.msg import PoseStamped


class BFSPlanner(Node):

    def __init__(self):

        super().__init__('bfs_planner')

        self.map_data = None
        self.already_planned = False

        # ======================================================
        # PARAMETERS
        # ======================================================
        #
        # Default goal used by the BFS example.
        #
        # Students can change it when launching:
        #
        # ros2 launch b31ys_path_planning bfs_planner.launch.py \
        #     goal_x:=2.5 goal_y:=-7.5
        #
        # ======================================================

        self.declare_parameter(
            'goal_x',
            1.0
        )

        self.declare_parameter(
            'goal_y',
            -3.0
        )

        self.goal_x = (
            self.get_parameter('goal_x')
            .get_parameter_value()
            .double_value
        )

        self.goal_y = (
            self.get_parameter('goal_y')
            .get_parameter_value()
            .double_value
        )

        self.get_logger().info(
            f"Goal position: "
            f"({self.goal_x}, {self.goal_y})"
        )

        # ======================================================
        # MAP SUBSCRIBER
        # ======================================================
        #
        # The ROS 2 map_server uses TRANSIENT_LOCAL durability.
        #
        # This allows the planner to receive the map even if the
        # map server published it before this node started.
        #
        # ======================================================

        map_qos = QoSProfile(
            depth=1
        )

        map_qos.reliability = (
            ReliabilityPolicy.RELIABLE
        )

        map_qos.durability = (
            DurabilityPolicy.TRANSIENT_LOCAL
        )

        self.map_sub = self.create_subscription(
            OccupancyGrid,
            '/map',
            self.map_callback,
            map_qos
        )

        # ======================================================
        # PATH PUBLISHER
        # ======================================================

        path_qos = QoSProfile(
            depth=1
        )

        path_qos.reliability = (
            ReliabilityPolicy.RELIABLE
        )

        path_qos.durability = (
            DurabilityPolicy.TRANSIENT_LOCAL
        )

        self.path_pub = self.create_publisher(
            Path,
            '/planned_path',
            path_qos
        )

        self.get_logger().info(
            "Waiting for map..."
        )


    # ==========================================================
    # MAP CALLBACK
    # ==========================================================

    def map_callback(
        self,
        msg
    ):

        # Only plan once
        if self.already_planned:
            return

        self.map_data = msg
        self.already_planned = True

        self.get_logger().info(
            "Map received!"
        )

        # ------------------------------------------------------
        # Starting position
        #
        # For this assignment the robot starts at (0,0)
        # in the map frame.
        # ------------------------------------------------------

        start_world = (
            0.0,
            0.0
        )

        goal_world = (
            self.goal_x,
            self.goal_y
        )

        # Convert world coordinates to occupancy-grid cells

        start = self.world_to_grid(
            start_world,
            self.map_data.info
        )

        goal = self.world_to_grid(
            goal_world,
            self.map_data.info
        )

        self.get_logger().info(
            f"Start world position: {start_world}"
        )

        self.get_logger().info(
            f"Goal world position: {goal_world}"
        )

        self.get_logger().info(
            f"Start grid cell: {start}"
        )

        self.get_logger().info(
            f"Goal grid cell: {goal}"
        )

        # ------------------------------------------------------
        # Check that start and goal are valid
        # ------------------------------------------------------

        if not self.is_free(start):

            self.get_logger().error(
                "Start position is not in free space."
            )

            return

        if not self.is_free(goal):

            self.get_logger().error(
                "Goal position is not in free space."
            )

            return

        # ------------------------------------------------------
        # Build graph from occupancy grid
        # ------------------------------------------------------

        self.get_logger().info(
            "Building graph..."
        )

        graph = self.build_graph()

        self.get_logger().info(
            f"Graph contains {len(graph)} free cells."
        )

        # ------------------------------------------------------
        # Run BFS
        # ------------------------------------------------------

        self.get_logger().info(
            "Running BFS..."
        )

        found, path = self.BFSPath(
            graph,
            start,
            goal
        )

        # ------------------------------------------------------
        # Publish result
        # ------------------------------------------------------

        if found:

            self.get_logger().info(
                "===================================="
            )

            self.get_logger().info(
                f"PATH FOUND: {len(path)} points"
            )

            self.get_logger().info(
                "===================================="
            )

            self.publish_path(
                path
            )

        else:

            self.get_logger().error(
                "No path found!"
            )


    # ==========================================================
    # WORLD TO GRID
    # ==========================================================

    def world_to_grid(
        self,
        world,
        map_info
    ):

        """
        Convert coordinates in metres in the map frame to
        occupancy-grid cell coordinates.
        """

        resolution = (
            map_info.resolution
        )

        origin = (
            map_info.origin.position
        )

        gx = int(
            (
                world[0]
                - origin.x
            )
            / resolution
        )

        gy = int(
            (
                world[1]
                - origin.y
            )
            / resolution
        )

        return (
            gx,
            gy
        )


    # ==========================================================
    # GRID TO WORLD
    # ==========================================================

    def grid_to_world(
        self,
        cell
    ):

        """
        Convert a grid cell back to coordinates in metres.
        """

        resolution = (
            self.map_data.info.resolution
        )

        origin = (
            self.map_data.info.origin.position
        )

        wx = (
            cell[0] * resolution
            + origin.x
            + resolution / 2.0
        )

        wy = (
            cell[1] * resolution
            + origin.y
            + resolution / 2.0
        )

        return (
            wx,
            wy
        )


    # ==========================================================
    # CHECK WHETHER CELL IS FREE
    # ==========================================================

    def is_free(
        self,
        cell
    ):

        """
        Check if an occupancy-grid cell is free.

        OccupancyGrid values:

            0   = free
            100 = occupied
            -1  = unknown
        """

        x, y = cell

        width = (
            self.map_data.info.width
        )

        height = (
            self.map_data.info.height
        )

        # Check map boundaries

        if not (
            0 <= x < width
            and
            0 <= y < height
        ):

            return False

        index = (
            y * width + x
        )

        value = (
            self.map_data.data[index]
        )

        return (
            value == 0
        )


    # ==========================================================
    # GET NEIGHBOURS
    # ==========================================================

    def get_neighbors(
        self,
        cell
    ):

        """
        Return the free neighbours of a grid cell.

        We use a four-connected graph:

                    (x,y+1)
                       |
                       |
        (x-1,y) ---- (x,y) ---- (x+1,y)
                       |
                       |
                    (x,y-1)
        """

        x, y = cell

        candidates = [

            (x + 1, y),

            (x - 1, y),

            (x, y + 1),

            (x, y - 1)

        ]

        neighbors = []

        for candidate in candidates:

            if self.is_free(
                candidate
            ):

                neighbors.append(
                    candidate
                )

        return neighbors


    # ==========================================================
    # BUILD GRAPH
    # ==========================================================

    def build_graph(
        self
    ):

        """
        Represent the occupancy grid as an adjacency-list graph.

        Each free cell is a node.

        Each node is connected to its free neighbours.

        Example:

            graph[(10, 20)] = [
                (11, 20),
                (9, 20),
                (10, 21),
                (10, 19)
            ]
        """

        graph = {}

        width = (
            self.map_data.info.width
        )

        height = (
            self.map_data.info.height
        )

        for y in range(
            height
        ):

            for x in range(
                width
            ):

                node = (
                    x,
                    y
                )

                if self.is_free(
                    node
                ):

                    graph[node] = (
                        self.get_neighbors(
                            node
                        )
                    )

        return graph


    # ==========================================================
    # BFS PATH PLANNING
    # ==========================================================

    def BFSPath(
        self,
        graph,
        start,
        goal
    ):

        """
        Perform Breadth-First Search (BFS) to find the shortest
        path from start to goal.

        This implementation intentionally uses simple Python
        lists so that the algorithm is easy to understand.

        Three structures are used:

            queue
                Nodes waiting to be processed.

            open_nodes
                Nodes that have already been discovered.

            visited
                Nodes that have already been fully explored.

        The parent dictionary is used later to reconstruct the
        path.
        """

        # ------------------------------------------------------
        # Initially only the starting node is known.
        # ------------------------------------------------------

        queue = [
            start
        ]

        open_nodes = [
            start
        ]

        visited = []

        parent = {}

        # ------------------------------------------------------
        # Continue until there are no nodes left to explore.
        # ------------------------------------------------------

        while queue:

            # BFS uses FIFO:
            #
            # Remove the FIRST element from the queue.

            current = (
                queue.pop(0)
            )

            # The node is no longer waiting to be explored.

            open_nodes.remove(
                current
            )

            # Mark it as fully explored.

            visited.append(
                current
            )

            # --------------------------------------------------
            # Goal reached
            # --------------------------------------------------

            if current == goal:

                path = (
                    self.backtrace(
                        parent,
                        start,
                        goal
                    )
                )

                return (
                    True,
                    path
                )

            # --------------------------------------------------
            # Explore neighbouring nodes
            # --------------------------------------------------

            for neighbor in graph.get(
                current,
                []
            ):

                # Only add a node if we have never seen it
                # before.

                if (
                    neighbor not in open_nodes
                    and
                    neighbor not in visited
                ):

                    # Add it to the end of the queue.

                    queue.append(
                        neighbor
                    )

                    # Remember that it has been discovered.

                    open_nodes.append(
                        neighbor
                    )

                    # Store how we reached this node.
                    #
                    # Later:
                    #
                    # goal -> parent -> parent -> ... -> start

                    parent[neighbor] = (
                        current
                    )

        # ------------------------------------------------------
        # Queue became empty without reaching the goal.
        # ------------------------------------------------------

        return (
            False,
            []
        )


    # ==========================================================
    # BACKTRACE
    # ==========================================================

    def backtrace(
        self,
        parent,
        start,
        goal
    ):

        """
        Reconstruct the path by following the parent dictionary
        backwards from goal to start.
        """

        path = [
            goal
        ]

        current = goal

        while current != start:

            current = (
                parent[current]
            )

            path.append(
                current
            )

        # Currently:
        #
        # goal -> ... -> start
        #
        # Reverse it to obtain:
        #
        # start -> ... -> goal

        path.reverse()

        return path


    # ==========================================================
    # PUBLISH PATH
    # ==========================================================

    def publish_path(
        self,
        path_cells
    ):

        """
        Convert the path from grid cells to a nav_msgs/Path
        message and publish it on /planned_path.
        """

        path_msg = Path()

        path_msg.header.frame_id = (
            'map'
        )

        path_msg.header.stamp = (
            self.get_clock()
            .now()
            .to_msg()
        )

        # ------------------------------------------------------
        # Convert every grid cell into a PoseStamped.
        # ------------------------------------------------------

        for cell in path_cells:

            wx, wy = (
                self.grid_to_world(
                    cell
                )
            )

            pose = (
                PoseStamped()
            )

            pose.header.frame_id = (
                'map'
            )

            pose.header.stamp = (
                path_msg.header.stamp
            )

            pose.pose.position.x = (
                wx
            )

            pose.pose.position.y = (
                wy
            )

            pose.pose.position.z = (
                0.0
            )

            # Identity quaternion
            pose.pose.orientation.x = 0.0
            pose.pose.orientation.y = 0.0
            pose.pose.orientation.z = 0.0
            pose.pose.orientation.w = 1.0

            path_msg.poses.append(
                pose
            )

        # ------------------------------------------------------
        # Publish path
        # ------------------------------------------------------

        self.path_pub.publish(
            path_msg
        )

        self.get_logger().info(
            "Path published on /planned_path"
        )


# ==============================================================
# MAIN
# ==============================================================

def main(
    args=None
):

    rclpy.init(
        args=args
    )

    node = (
        BFSPlanner()
    )

    try:

        rclpy.spin(
            node
        )

    except KeyboardInterrupt:

        pass

    finally:

        node.destroy_node()

        rclpy.shutdown()


if __name__ == '__main__':

    main()