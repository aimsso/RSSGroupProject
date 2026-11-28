#!/usr/bin/env python3

import hashlib
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy
)

from nav_msgs.msg import OccupancyGrid, Path
from geometry_msgs.msg import PoseStamped


class AStarPlanner(Node):

    def __init__(self):

        super().__init__('a_star_planner')

        self.map_data = None
        self.already_planned = False

        # ------------------------------------------------------
        # Student name
        # ------------------------------------------------------

        self.declare_parameter(
            'student_name',
            'default_student'
        )

        self.student_name = (
            self.get_parameter('student_name')
            .get_parameter_value()
            .string_value
        )

        self.get_logger().info(
            f"Student name: {self.student_name}"
        )

        # ------------------------------------------------------
        # Subscribe to the map
        #
        # The static map is published using TRANSIENT_LOCAL QoS.
        # This means that this node can receive the map even if
        # the map was published before this node started.
        # ------------------------------------------------------

        map_qos = QoSProfile(depth=1)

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

        # ------------------------------------------------------
        # Publisher for the planned path
        # ------------------------------------------------------

        path_qos = QoSProfile(depth=1)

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

    def map_callback(self, msg):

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
        # For this assignment we assume that the robot starts
        # at position (0,0) in the map frame.
        # ------------------------------------------------------

        start_world = (0.0, 0.0)

        start = self.world_to_grid(
            start_world,
            self.map_data.info
        )

        # ------------------------------------------------------
        # Generate a goal based on the student's name.
        #
        # The goal is deterministic:
        # the same student name will always generate the same
        # goal.
        #
        # If the generated cell is occupied or unreachable,
        # another goal is generated.
        # ------------------------------------------------------

        goal = None

        for attempt in range(100):

            candidate = self.get_goal_from_name(
                self.student_name,
                attempt
            )

            if (
                self.is_free(candidate)
                and self.is_reachable(candidate)
            ):

                goal = candidate
                break

        if goal is None:

            self.get_logger().error(
                "Could not generate a reachable goal."
            )

            return

        # ------------------------------------------------------
        # Print start and goal
        # ------------------------------------------------------

        self.get_logger().info(
            f"Start grid cell: {start}"
        )

        self.get_logger().info(
            f"Goal grid cell: {goal}"
        )

        # ------------------------------------------------------
        # Build the graph
        # ------------------------------------------------------

        self.get_logger().info(
            "Building graph..."
        )

        graph = self.build_graph()

        self.get_logger().info(
            f"Graph contains {len(graph)} free cells."
        )

        # ------------------------------------------------------
        # Run A*
        # ------------------------------------------------------

        self.get_logger().info(
            "Running A*..."
        )

        found, path = self.astar(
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

            self.publish_path(path)

        else:

            self.get_logger().error(
                "No path found!"
            )


    # ==========================================================
    # GOAL GENERATION
    # ==========================================================

    def get_goal_from_name(
        self,
        student_name,
        attempt=0
    ):

        """
        Generate a deterministic goal cell from the student's
        name.

        Different student names should normally generate
        different goals.
        """

        hash_input = (
            f"{student_name}_{attempt}"
        )

        hash_value = int(
            hashlib.md5(
                hash_input.encode()
            ).hexdigest(),
            16
        )

        width = (
            self.map_data.info.width
        )

        height = (
            self.map_data.info.height
        )

        goal_x = (
            hash_value % width
        )

        goal_y = (
            (hash_value // width)
            % height
        )

        return (
            goal_x,
            goal_y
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
        Convert coordinates from metres in the map frame to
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
        Convert a grid cell to coordinates in metres in the
        map frame.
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
    # CHECK WHETHER A CELL IS FREE
    # ==========================================================

    def is_free(
        self,
        cell
    ):

        """
        Return True if the specified occupancy-grid cell is
        free.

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

        # Check boundaries
        if not (
            0 <= x < width
            and
            0 <= y < height
        ):

            return False

        index = (
            y * width + x
        )

        return (
            self.map_data.data[index]
            == 0
        )


    # ==========================================================
    # GET NEIGHBOURS
    # ==========================================================

    def get_neighbors(
        self,
        cell
    ):

        """
        Return all free neighbours of a grid cell.

        We use a 4-connected grid:

                      up

                       |
                       |

              left -- X -- right

                       |
                       |

                     down
        """

        x, y = cell

        candidates = [

            (x + 1, y),

            (x - 1, y),

            (x, y + 1),

            (x, y - 1)
        ]

        neighbours = []

        for candidate in candidates:

            if self.is_free(candidate):

                neighbours.append(
                    candidate
                )

        return neighbours


    # ==========================================================
    # BUILD GRAPH
    # ==========================================================

    def build_graph(self):

        """
        Convert the OccupancyGrid into an adjacency-list graph.

        Each free grid cell becomes a node.

        Each node is connected to its free neighbours.

        The resulting structure looks like:

            graph[(x, y)] =
                [(x1, y1), (x2, y2), ...]
        """

        graph = {}

        width = (
            self.map_data.info.width
        )

        height = (
            self.map_data.info.height
        )

        for y in range(height):

            for x in range(width):

                node = (
                    x,
                    y
                )

                if self.is_free(node):

                    graph[node] = (
                        self.get_neighbors(
                            node
                        )
                    )

        return graph


    # ==========================================================
    # REACHABILITY CHECK
    # ==========================================================

    def is_reachable(
        self,
        goal
    ):

        """
        Check whether a generated goal can be reached from the
        fixed start position.

        This function uses BFS internally only to make sure that
        students are given a valid goal.

        Students do NOT need to modify this function.
        """

        start = self.world_to_grid(
            (0.0, 0.0),
            self.map_data.info
        )

        if not self.is_free(start):

            return False

        queue = deque(
            [start]
        )

        visited = {
            start
        }

        while queue:

            current = (
                queue.popleft()
            )

            if current == goal:

                return True

            for neighbor in (
                self.get_neighbors(
                    current
                )
            ):

                if (
                    neighbor
                    not in visited
                ):

                    visited.add(
                        neighbor
                    )

                    queue.append(
                        neighbor
                    )

        return False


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
        Reconstruct the path after the search reaches the goal.

        The parent dictionary should contain relationships such
        as:

            parent[child] = previous_node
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

        path.reverse()

        return path


    # ==========================================================
    # HEURISTIC
    # ==========================================================

    def heuristic(
        self,
        node,
        goal
    ):

        """
        Manhattan distance heuristic.

        This is suitable for the 4-connected grid used in this
        assignment.

        h(n) =
            |x_node - x_goal|
            +
            |y_node - y_goal|
        """

        return (
            abs(
                node[0]
                - goal[0]
            )
            +
            abs(
                node[1]
                - goal[1]
            )
        )


    # ==========================================================
    # A* ALGORITHM
    # ==========================================================

    def astar(
        self,
        graph,
        start,
        goal
    ):

        """
        Perform A* search to find the shortest path from start
        to goal.

        Parameters
        ----------

        graph:
            adjacency-list representation of the grid

        start:
            starting grid cell (x, y)

        goal:
            goal grid cell (x, y)


        Returns
        -------

        found:
            True if the goal was found

        path:
            list containing the cells of the planned path


        --------------------------------------------------------

        YOUR TASK:

        Implement the A* algorithm.

        Remember:

                    f(n) = g(n) + h(n)

        where:

            g(n)
                is the cost from the start to node n

            h(n)
                is the heuristic estimate from node n
                to the goal


        Useful functions already provided:

            self.heuristic(node, goal)

            self.backtrace(
                parent,
                start,
                goal
            )

            graph.get(node, [])


        The graph is represented as:

            graph[node] = [neighbour1,
                           neighbour2,
                           ...]


        Each movement between neighbouring cells has cost 1.

        --------------------------------------------------------
        """

        # ======================================================
        #              PUT YOUR CODE HERE
        # ======================================================


        self.get_logger().warn(
            "A* algorithm not implemented. Put your code in astar()."
        )


        # ======================================================
        # If no path is found, return:
        # ======================================================

        return False, []
        


    # ==========================================================
    # PUBLISH PATH
    # ==========================================================

    def publish_path(
        self,
        path_cells
    ):

        """
        Convert the grid path to a nav_msgs/Path message and
        publish it for visualisation in RViz.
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

            pose.pose.position.x = wx

            pose.pose.position.y = wy

            pose.pose.position.z = 0.0

            # Identity quaternion
            pose.pose.orientation.x = 0.0
            pose.pose.orientation.y = 0.0
            pose.pose.orientation.z = 0.0
            pose.pose.orientation.w = 1.0

            path_msg.poses.append(
                pose
            )

        self.path_pub.publish(
            path_msg
        )

        self.get_logger().info(
            "Path published on /planned_path"
        )


# ==============================================================
# MAIN
# ==============================================================

def main(args=None):

    rclpy.init(
        args=args
    )

    node = (
        AStarPlanner()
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