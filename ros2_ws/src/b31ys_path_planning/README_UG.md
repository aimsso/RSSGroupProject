# B31YS Assignment 2 — Path Planning with A*

## Undergraduate Assignment

## Overview

In this assignment you will implement the **A*** path-planning algorithm for a simulated ROSbot operating in a known environment.

A complete **Breadth-First Search (BFS)** implementation is provided as an example.

Your task is to complete the missing A* search algorithm and use it to generate a collision-free path from the robot's start position to a student-specific goal.

The supplied ROS 2 environment includes:

* a simulated ROSbot;
* a Gazebo environment;
* a known occupancy-grid map;
* RViz visualisation;
* a complete BFS example;
* an incomplete A* planner;
* a path-following node capable of executing a valid `nav_msgs/Path`.

---

# 1. Learning Objectives

By completing this assignment you should be able to:

* understand graph-based path planning;
* explain the difference between BFS and A*;
* use a heuristic to guide graph search;
* reconstruct a path using parent relationships;
* integrate a planning algorithm with ROS 2;
* publish and visualise a path using ROS messages;
* test a planner in simulation.

---

# 2. A* Search

A* evaluates candidate nodes using:

$$
f(n) = g(n) + h(n)
$$

where:

* \(g(n)\) is the cost from the start node to node \(n\);
* \(h(n)\) is an estimate of the remaining cost from \(n\) to the goal;
* \(f(n)\) is the estimated total cost of a path through \(n\).

For this assignment the graph is a 4-connected occupancy grid.

A suitable heuristic is the **Manhattan distance**:

$$
h(n) =
|x_n-x_g|+
|y_n-y_g|
$$

where \((x_n,y_n)\) is the current grid cell and \((x_g,y_g)\) is the goal cell.

---

# 3. Assignment Files

Your main implementation file is:

```text
~/ros2_ws/src/b31ys_path_planning/
b31ys_path_planning/a_star_planner_grid.py
```

The supplied BFS example is:

```text
b31ys_path_planning/bfs_planner_grid.py
```

The simulation launch file is:

```text
launch/rosbot_wmap.launch.py
```

The A* launch file is:

```text
launch/a_star_planner.launch.py
```

---

# 4. Important

You should only need to modify the `astar()` function inside:

```text
a_star_planner_grid.py
```

The rest of the ROS 2 infrastructure is already provided.

Do not hard-code:

* the path;
* the start-to-goal route;
* a sequence of cells;
* a solution for one particular student name.

Your implementation must operate on the graph supplied to `astar()`.

---

# 5. Starting the Simulation

Open a terminal and run:

```bash
source ~/ros2_ws/install/setup.bash

ros2 launch b31ys_path_planning rosbot_wmap.launch.py
```

This starts:

* Gazebo;
* ROSbot;
* the assignment world;
* the occupancy map;
* RViz.

Keep this terminal running.

---

# 6. Supplied BFS Example

Before implementing A*, run the supplied BFS planner.

Open a second terminal:

```bash
source ~/ros2_ws/install/setup.bash

ros2 launch b31ys_path_planning bfs_planner.launch.py
```

The BFS planner should:

1. receive the occupancy map;
2. build a graph representing the free cells;
3. search from the start to the goal;
4. reconstruct the route;
5. publish the route on:

```text
/planned_path
```

The resulting path should appear in RViz.

Study the BFS implementation carefully.

It demonstrates:

* how the graph is represented;
* how neighbours are accessed;
* how parent relationships are stored;
* how the final path is reconstructed.

You should not simply copy BFS and submit it as A*.

---

# 7. Your A* Implementation

Open:

```text
b31ys_path_planning/a_star_planner_grid.py
```

Locate:

```python
def astar(self, graph, start, goal):
```

This is the section you must implement.

Your function receives:

```text
graph
```

A graph where each valid grid cell maps to its valid neighbours.

```text
start
```

The starting grid cell.

```text
goal
```

The goal grid cell.

Your function must return:

```python
True, path
```

when a valid path exists.

If no route exists, return:

```python
False, []
```

The returned `path` must begin at `start` and finish at `goal`.

---

# 8. Suggested Data

Your A* implementation will normally require:

* an open set;
* a cost-to-come value \(g\);
* a priority based on \(f=g+h\);
* parent information;
* some method of recording processed nodes.

You may use standard Python data structures.

For example, Python provides:

```python
import heapq
```

for implementing a priority queue.

Exactly how you structure the algorithm is your decision.

---

# 9. Heuristic

A Manhattan-distance helper is provided for the grid.

Conceptually:

```python
abs(current_x - goal_x) + \
abs(current_y - goal_y)
```

Your search should use the heuristic to determine which candidate node should be explored next.

A correct implementation should still return an optimal route on the supplied unit-cost 4-connected grid.

---

# 10. Building Your Code

After modifying your source code:

```bash
cd ~/ros2_ws

colcon build --packages-select b31ys_path_planning

source install/setup.bash
```

Remember to source the workspace in every new terminal:

```bash
source ~/ros2_ws/install/setup.bash
```

---

# 11. Running Your A* Planner

With the simulation still running, open another terminal:

```bash
source ~/ros2_ws/install/setup.bash

ros2 launch b31ys_path_planning a_star_planner.launch.py \
student_name:=YourName
```

Replace:

```text
YourName
```

with your own name.

For example:

```bash
ros2 launch b31ys_path_planning a_star_planner.launch.py \
student_name:=JohnSmith
```

Use the same spelling of your name for development and for your final submission.

---

# 12. Student-Specific Goal

Each student receives a deterministic goal generated from their name.

This means different students may receive different start-to-goal planning problems.

The goal is generated automatically by the supplied code.

You must not modify the goal-generation mechanism or hard-code a route for your generated goal.

---

# 13. Successful Output

A successful run should report that a path has been found and should publish a path on:

```text
/planned_path
```

The path should also appear in RViz.

Your terminal output will include information such as:

```text
Running A*...
PATH FOUND
```

and the number of path points.

The exact number of path points depends on your generated goal.

---

# 14. Testing Path Execution

Once your planner generates a valid path, open another terminal and run:

```bash
source ~/ros2_ws/install/setup.bash

ros2 run b31ys_path_planning path_follower \
--ros-args -p use_sim_time:=true
```

The robot should attempt to follow the path published on:

```text
/planned_path
```

Use the simulation to confirm that your path is valid.

---

# 15. Expected A* Behaviour

Your implementation should:

* begin at the supplied start node;
* terminate at the supplied goal;
* traverse only valid graph edges;
* avoid occupied cells;
* use the supplied heuristic;
* find an optimal path on the supplied grid;
* correctly report failure if no path exists.

Your implementation must also work for goals other than the one generated by your own name.

---

# 16. Common Problems

## Planner still says A* is not implemented

Check that you edited:

```text
~/ros2_ws/src/b31ys_path_planning/
b31ys_path_planning/a_star_planner_grid.py
```

and rebuilt:

```bash
cd ~/ros2_ws

colcon build --packages-select b31ys_path_planning

source install/setup.bash
```

---

## ROS cannot find the package

Run:

```bash
source ~/ros2_ws/install/setup.bash
```

---

## The map does not appear

Ensure the main simulation is running:

```bash
ros2 launch b31ys_path_planning rosbot_wmap.launch.py
```

---

## The old path is still visible in RViz

Stop previous planner nodes before testing a new planner.

You can inspect active nodes using:

```bash
ros2 node list
```

---

## Robot does not follow the path

First verify that a valid path exists:

```bash
ros2 topic echo /planned_path --once
```

Then run:

```bash
ros2 run b31ys_path_planning path_follower \
--ros-args -p use_sim_time:=true
```

---

# 17. Submission

Submit the following items.

## 1. Source Code

Submit your completed:

```text
a_star_planner_grid.py
```

Your `astar()` implementation must be clearly identifiable.

---

## 2. RViz Screenshot

Provide a screenshot showing:

* the occupancy map;
* the ROSbot;
* the planned A* path.

---

## 3. Terminal Evidence

Provide terminal output showing a successful A* run, including:

* successful path finding;
* the reported number of path points.

---

# 18. Restrictions

You may use standard Python functionality.

You may not:

* use an existing A* implementation from an external path-planning library;
* use Nav2's global planner instead of your implementation;
* hard-code the path;
* hard-code the solution for your generated goal;
* modify the supplied goal to make the problem easier;
* replace the assignment with another planning algorithm.

The submitted path must be generated by your own implementation of A*.

---

# 19. Assessment

Your implementation will be assessed on:

* correctness of the A* search;
* correct use of a heuristic;
* validity of the returned path;
* ability to find an optimal route;
* handling of different planning problems;
* handling of failure cases;
* ROS 2 integration;
* code clarity.

Automated tests may use graphs and start/goal pairs that differ from the example used during development.

---

# Recommended Workflow

```text
Start ROSbot simulation
        |
        v
Run supplied BFS
        |
        v
Study BFS graph search
        |
        v
Implement astar()
        |
        v
Build package
        |
        v
Run A* using your student name
        |
        v
Inspect /planned_path in RViz
        |
        v
Execute path with ROSbot
        |
        v
Submit code + evidence
```
