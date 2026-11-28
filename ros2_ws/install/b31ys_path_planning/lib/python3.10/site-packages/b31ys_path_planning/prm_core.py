import random
import numpy as np
import math
from collections import defaultdict
import heapq
from b31ys_path_planning.marker_visualisation import MarkerViz


class PRMCore:

    def __init__(
        self,
        occupancy,
        resolution,
        origin,
        robot_radius=0.0
    ):
        """
        Core PRM implementation.

        Parameters
        ----------
        occupancy:
            2-D occupancy grid.

            0   = free
            100 = occupied
            -1  = unknown

        resolution:
            Map resolution in metres/cell.

        origin:
            World coordinate of grid origin:
            (x, y)

        robot_radius:
            Radius used for configuration-space
            collision checking.
        """

        self.occupancy = occupancy
        self.resolution = resolution
        self.origin = origin
        self.robot_radius = robot_radius
        self.markers = MarkerViz(self.origin, self.resolution)


    def sample_free(
        self,
        num_samples,
        seed
    ):
        """
        Generate random configurations in valid free space.

        Return:
            [(x1, y1), (x2, y2), ...]

        Coordinates are in world/map coordinates.

        """

        shape = self.occupancy.shape 
        self.inflated_obstacles = np.copy(self.occupancy)
        radius_cells = math.ceil(self.robot_radius / self.resolution)

        free_samples = [None] * num_samples
        random.seed(seed)

        obstacle_row, obstacle_col = np.where(self.occupancy == 100) # find the points with obsacles

        # go through the obstacle points and inflate the obstacle so that there is a radius the size of the robot around them, this will help 
        # avoid collisions later, circle calculated using euclidean distance based on the robot radius.
        for row, col in zip(obstacle_row, obstacle_col):
            radius_values = [(row - radius_cells, row + 1 + radius_cells), (col - radius_cells, col + 1 + radius_cells)]
    
            for index in range(len(radius_values)):
                #cap the values so they dont go over the map limit
                    radius_values[index] = np.clip(radius_values[index], 0,  shape[index] -1)

            radius_row =  radius_values[0]
            radius_col = radius_values[1]
            for distance_row in range(radius_row[0], radius_row[1]):
                for distance_col in range(radius_col[0], radius_col[1]):
                    if  math.sqrt((distance_col - col ) **2 + (distance_row - row)**2) <= radius_cells:
                        if self.occupancy[distance_row][distance_col] == 0 or self.occupancy[distance_row][distance_col] == -1:
                            self.inflated_obstacles[distance_row][distance_col] = 100

        #find free samples using uniform random sampling
        for sample in range(num_samples):
            while free_samples[sample] is None:
                x = int(random.uniform(0, shape[1]))
                y=  int(random.uniform(0, shape[0]))
                cur_sample = self.inflated_obstacles[y][x]
                if cur_sample == 0:
                    free_samples[sample] = (x , y)

        return free_samples

    def edge_collision_free(
        self,
        point_a,
        point_b
    ):
        """
        Return True only if the entire motion between
        point_a and point_b is collision-free.

        Robot clearance must be considered using
        self.robot_radius.
        """

        steps = 0

        distance = math.sqrt((point_a[0] - point_b[0] ) **2 + (point_a[1] - point_b[1])**2)

        norm_y = (point_b[1] - point_a[1]) / distance
        norm_x = (point_b[0] - point_a[0]) / distance

        while steps <= distance:
            #normalise values to get steps on the euclidean line distance
            x = math.floor(point_a[0] + steps * norm_x)
            y = math.floor(point_a[1] + steps * norm_y)

            if not (0 <= y < len(self.inflated_obstacles) and 0 <= x < len(self.inflated_obstacles[0])):
                return False

             # if it hit an obstacle then edge is not collision free, if it hits an unknown then it can also not travel through since we don't know what it is
             # so could potentially cause a collision
            if self.inflated_obstacles[y][x] == 100 or self.inflated_obstacles[y][x] == -1:
                return False
            
            steps += 0.5 #number of steps, generally aiming for more than one per grid cel

        return True

    def a_star(
            self,
            start,
            goal,
            graph
        ):
            parent_dict = {start: None}
            open_path = [( math.sqrt((start[0] - goal[0] ) **2 + (start[1] - goal[1])**2),start)]
            closed_path = []
            gscore = {start: 0}
            current_node = start
            found = False

            while len(open_path) > 0: 
                #heapqpop takes lowest and preserves queue order
                current_node = heapq.heappop(open_path)
                node_coords = current_node[1]
                closed_path.append(node_coords)
                if node_coords == goal:
                    found = True
                    break
    
                for point in graph[node_coords]:
                    #if point is visted already skip
                    if point in closed_path:
                        continue

                    #calulate heuristics using euclidean distance since we are not restricted to moving in a grid pattern.
                    g = gscore[node_coords] + math.sqrt((node_coords[0] - point[0] ) **2 + (node_coords[1] - point[1])**2)
                    h = math.sqrt((point[0] - goal[0] ) **2 + (point[1] - goal[1])**2)
                    f = g + h

                    # if it already exists in path with smaller heuristics then skip
                    if point not in gscore or g < gscore[point]:
                        gscore[point] = g
                    else:
                        continue

                    heapq.heappush(open_path, (f,point))
                    parent_dict[point] = node_coords
    
            if not found:
                return []
            else:
                return parent_dict #Used to work out the path by working backwards


    def plan(
        self,
        start,
        goal,
        num_samples,
        k_neighbours,
        seed
    ):
        """
        Construct a PRM and find a route.

        Return the final path in world coordinates:

            [
                (x0, y0),
                (x1, y1),
                ...
                (x_goal, y_goal)
            ]

        Return [] if no path exists.
        """
        self.markers.get_logger().info('plan called')

        free_samples = self.sample_free(num_samples, seed)

        #convert into cell co-ords
        if goal not in free_samples:
            goal = ((goal[0]- self.origin[0])/self.resolution, (goal[1] - self.origin[1])/self.resolution)
            free_samples.append(goal)

        if start not in free_samples:
            start = ((start[0]- self.origin[0])/self.resolution, (start[1]- self.origin[1])/self.resolution)
            free_samples.append(start)

        #construct graph of free samples, finding the k-nearest node based of the k-smallest distances
        graph = defaultdict(list) 

        for cur_sample in free_samples:
            distances = []
            for all_sample in free_samples:
                if all_sample != cur_sample:
                    distance = math.sqrt((cur_sample[0] - all_sample[0] ) **2 + (cur_sample[1] - all_sample[1])**2)
                    distances.append((distance, all_sample))
            distances.sort()
            for distance in distances[:k_neighbours]:
                if distance[1] in graph[cur_sample]:
                    continue
                if self.edge_collision_free(cur_sample, distance[1]):
                    graph[cur_sample].append(distance[1])
                    graph[distance[1]].append(cur_sample)

        
        #marker publish so that it looks nice in rviz
        self.markers.publish_markers(graph, free_samples)


        #A* path search
        paths = self.a_star(start, goal, graph)

        if paths == []:
            return paths

        point = goal
        path = [goal]

        #backtrace A* from goal
        while paths[point] != None: 
            path.append(paths[point])
            point = paths[point]

        #convert path into map resolution
        for index in range(len(path)):
            path[index] = (self.origin[0] + path[index][0] * self.resolution, self.origin[1] + path[index][1] * self.resolution)

        #path is goal first so make it start first
        path.reverse()
        return path

        

                
                
                
            
                 


        

                    

