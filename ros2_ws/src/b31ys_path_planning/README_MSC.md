# B31YS Assignment 2 — Probabilistic Roadmap Path Planning

## MSc Assignment

## Overview

In this assignment you will implement a **Probabilistic Roadmap (PRM)** planner for a simulated ROSbot operating in a known environment.

The supplied ROS 2 environment includes:

* a simulated ROSbot;
* a Gazebo environment;
* a known occupancy-grid map;
* RViz visualisation;
* robot localisation and TF;
* a ROS 2 wrapper for your PRM implementation;
* a path-following node capable of executing a valid `nav_msgs/Path`.

Unlike the undergraduate A* assignment, the graph used for planning is **not provided**.

You are responsible for generating and searching the roadmap.

---

# 1. Learning Objectives

By completing this assignment you should be able to:

* implement a sampling-based motion-planning method;
* construct a roadmap from an occupancy grid;
* reason about free-space sampling;
* implement geometric collision checking;
* account for the physical size of a robot;
* select appropriate roadmap connectivity parameters;
* search a generated roadmap;
* integrate a planning algorithm with ROS 2;
* experimentally evaluate the behaviour of a stochastic planner.

---

# 2. Assignment Objective

Implement a **Probabilistic Roadmap planner** that:

1. samples valid configurations in free space;
2. constructs a roadmap by connecting suitable samples;
3. rejects connections that intersect obstacles;
4. accounts for appropriate robot clearance;
5. inserts the start and goal into the roadmap;
6. searches the resulting graph for a valid route;
7. returns the route in world coordinates;
8. publishes the resulting route through the supplied ROS 2 planner.

The final path is published on:

```text
/planned_path
```

using:

```text
nav_msgs/msg/Path
```

---

# 3. Main Implementation File

Your primary implementation file is:

```text
~/ros2_ws/src/b31ys_path_planning/
b31ys_path_planning/prm_core.py
```

The supplied ROS 2 wrapper is:

```text
b31ys_path_planning/prm_planner.py
```

You should normally not need to substantially modify the supplied ROS wrapper.

Your main work is inside:

```python
class PRMCore:
```

---

# 4. Required Interface

Your implementation must preserve the supplied interface.

## Free-space sampling

```python
sample_free(
    self,
    num_samples,
    seed
)
```

This function must return valid free-space samples in world coordinates:

```python
[
    (x1, y1),
    (x2, y2),
    ...
]
```

---

## Edge collision checking

```python
edge_collision_free(
    self,
    point_a,
    point_b
)
```

This function must return:

```python
True
```

only if the complete motion between the two configurations is collision-free.

Checking only the endpoints is not sufficient.

---

## Planning

```python
plan(
    self,
    start,
    goal,
    num_samples,
    k_neighbours,
    seed
)
```

This function must construct and search the roadmap.

When a valid route exists, return:

```python
[
    (x_start, y_start),
    ...,
    (x_goal, y_goal)
]
```

When no path exists, return:

```python
[]
```

Do not change these function names or expected return formats.

---

# 5. Starting the Simulation

Open a terminal and run:

```bash
source ~/ros2_ws/install/setup.bash

ros2 launch b31ys_path_planning rosbot_wmap.launch.py
```

This starts:

* Gazebo;
* the ROSbot;
* the assignment world;
* the occupancy-grid map;
* RViz.

Keep this terminal running.

---

# 6. Running the PRM Planner

Open another terminal:

```bash
source ~/ros2_ws/install/setup.bash

ros2 launch b31ys_path_planning prm_planner.launch.py \
student_name:=YourName
```

Replace:

```text
YourName
```

with your own name.

For example:

```bash
ros2 launch b31ys_path_planning prm_planner.launch.py \
student_name:=JohnSmith
```

Use the same spelling throughout the assignment.

---

c

# 8. Occupancy Grid

Your planner receives the occupancy map as a two-dimensional array.

The main values are:

```text
0      free
100    occupied
-1     unknown
```

You are responsible for correctly interpreting:

* occupancy values;
* map resolution;
* map origin;
* world coordinates;
* grid coordinates.

Your planner must not generate configurations inside occupied space.

Unknown regions must not be treated as freely traversable unless you explicitly justify this design decision.

---

# 9. Free-Space Sampling

Your PRM must generate a set of candidate configurations in navigable free space.

The exact sampling strategy is your decision.

Your implementation must:

* generate the requested number of samples where feasible;
* avoid occupied configurations;
* use the supplied random seed;
* produce reproducible results for the same seed.

For example, two calls using:

```text
seed = 42
```

should generate the same sample set.

Do not hard-code the roadmap.

---

# 10. Roadmap Construction

After sampling, construct a graph connecting suitable configurations.

The exact connection strategy is left to you.

Possible considerations include:

* nearest-neighbour connectivity;
* connection radius;
* number of neighbours;
* roadmap density;
* collision-checking cost;
* graph connectivity;
* path quality.

The supplied interface includes:

```text
k_neighbours
```

which may be used as part of your roadmap strategy.

You may introduce additional internal parameters if appropriate.

---

# 11. Collision Checking

A candidate roadmap edge is valid only when the full connection between the two roadmap configurations is collision-free.

Checking:

```text
point_a
```

and:

```text
point_b
```

alone is not sufficient.

Your implementation must inspect the space between the two configurations.

How you implement this is your design choice.

---

# 12. Robot Clearance

The ROSbot has non-zero physical dimensions.

A path passing immediately beside an occupied cell may therefore be invalid even if the mathematical line itself does not enter that cell.

The PRM constructor receives:

```python
robot_radius
```

through:

```python
PRMCore(...)
```

Your collision-checking strategy must account for appropriate robot clearance.

The exact method is left to you.

Possible valid approaches include configuration-space reasoning or explicit clearance checking.

You should be prepared to explain your chosen approach.

---

# 13. Start and Goal

The robot starts approximately at:

```text
(0.0, 0.0)
```

in the `map` frame.

A deterministic goal is automatically generated from the student's name.

Different students may therefore receive different planning problems.

Your roadmap must incorporate both the supplied start and goal.

You must not:

* change the generated goal;
* hard-code a route to your particular goal;
* predefine roadmap nodes for one student name.

---

# 14. Searching the Roadmap

Once the roadmap has been constructed, use an appropriate graph-search method to find a route between start and goal.

The search method is your choice.

The final returned path must:

* begin at `start`;
* terminate at `goal`;
* consist only of valid roadmap connections;
* remain collision-free;
* use world coordinates.

---

# 15. Planner Parameters

The PRM launch file exposes parameters including:

```text
student_name
num_samples
k_neighbours
random_seed
robot_radius
```

For example:

```bash
ros2 launch b31ys_path_planning prm_planner.launch.py \
student_name:=JohnSmith \
num_samples:=500 \
k_neighbours:=15 \
random_seed:=42 \
robot_radius:=0.18
```

You should investigate how relevant PRM parameters affect planner performance.

---

# 16. Building Your Code

After modifying your implementation:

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

# 17. Expected Successful Behaviour

A successful run should eventually report:

```text
Running PRM...
PATH FOUND
```

and publish the resulting path to:

```text
/planned_path
```

The path should be visible in RViz.

The exact path may vary depending on:

* the random seed;
* the number of samples;
* roadmap connectivity;
* your implementation.

---

# 18. Path Execution

After generating a valid path, run:

```bash
source ~/ros2_ws/install/setup.bash

ros2 run b31ys_path_planning path_follower \
--ros-args -p use_sim_time:=true
```

The robot should follow the path without colliding with mapped obstacles.

Simulation execution is an important validation of your planner.

---

# 19. Roadmap Visualisation

In addition to displaying the final path, you should provide sufficient visualisation to understand your PRM.

You are encouraged to publish the roadmap using ROS 2 visualisation markers.

A suitable topic is:

```text
/prm_roadmap
```

Your visualisation should make it possible to identify, where appropriate:

* sampled roadmap nodes;
* accepted roadmap edges;
* start configuration;
* goal configuration;
* selected final path.

The implementation and presentation of this visualisation are left to you.

---

# 20. Experimental Evaluation

PRM is a stochastic sampling-based planner.

You must experimentally evaluate your implementation.

Evaluate at least **three different roadmap configurations**.

Your experiments should investigate at least **two PRM design parameters**.

Examples include:

* number of samples;
* number of neighbours;
* connection radius, if used;
* robot-clearance value;
* other justified roadmap parameters.

Consider metrics such as:

* roadmap construction time;
* graph-search time;
* total planning time;
* number of samples;
* number of roadmap edges;
* final path length;
* successful versus failed planning runs.

---

# 21. Repeated Trials

A single PRM run may not adequately characterise planner behaviour.

Where appropriate, repeat experiments using different random seeds.

Your evaluation should discuss the stochastic nature of PRM.

For final demonstrations and reproducible testing, your implementation must support a specified random seed.

---

# 22. Design Decisions

This is an MSc-level assignment.

You are expected to make and justify engineering decisions rather than being given a complete implementation recipe.

Examples include:

* how samples are generated;
* how neighbours are selected;
* how roadmap edges are validated;
* how the robot radius is considered;
* how start and goal are connected;
* which graph-search algorithm is used;
* how PRM parameters are selected.

There is not necessarily one correct implementation.

Your solution must, however, satisfy the required interface and generate valid collision-free paths.

---

# 23. Code Quality

Assessment will consider implementation quality as well as whether a path is found.

Your code should demonstrate:

* sensible decomposition into functions or methods;
* appropriate data structures;
* meaningful variable names;
* appropriate handling of failure cases;
* avoidance of unnecessary computation;
* appropriate comments;
* appropriate ROS 2 logging where relevant.

Avoid large monolithic functions where possible.

---

# 24. Failure Handling

A valid planner must also behave correctly when a path does not exist.

If no route is found:

```python
plan(...)
```

must return:

```python
[]
```

Do not publish an invalid path or a straight line through obstacles.

---

# 25. Restrictions

You may use standard Python and numerical functionality already available in the rosject.

You may not:

* use an existing PRM implementation;
* use OMPL to solve the assignment;
* use Nav2's global planner instead of your implementation;
* hard-code the roadmap;
* hard-code the final path;
* manually construct a route for your generated goal;
* bypass collision checking.

The roadmap and final path must be generated algorithmically from the supplied map.

---

# 26. Submission

Submit the following.

## 1. Source Code

Submit your completed PRM implementation.

The main file is:

```text
prm_core.py
```

Include any additional source files that are required by your implementation.

---

## 2. RViz Screenshot

Provide a screenshot showing:

* occupancy map;
* ROSbot;
* start and goal;
* PRM roadmap;
* final selected path.

---

## 3. Path Execution Evidence

Provide evidence that the simulated ROSbot can execute a valid generated PRM path.

---

## 4. Experimental Results`

Provide a concise experimental analysis including:

* parameters tested;
* experimental methodology;
* quantitative results;
* discussion of observed trade-offs.

Tables and plots may be used where appropriate.

---

# 27. Assessment Focus

The assignment assesses your ability to:

* implement probabilistic roadmap planning;
* reason about configuration-space validity;
* perform geometric collision checking;
* account for robot clearance;
* construct and search a roadmap;
* integrate an algorithm with ROS 2;
* evaluate a stochastic planning algorithm;
* analyse engineering trade-offs;
* produce clear and maintainable code.

Automated tests may use maps, start/goal positions, robot radii and random seeds that differ from your demonstration environment.

Your implementation must therefore be general and must not depend on one particular generated goal.

---

# Recommended Workflow

```text
Start ROSbot simulation
        |
        v
Inspect occupancy map
        |
        v
Implement free-space sampling
        |
        v
Implement collision checking
        |
        v
Construct roadmap
        |
        v
Insert start + goal
        |
        v
Search roadmap
        |
        v
Return world-coordinate path
        |
        v
Publish /planned_path
        |
        v
Visualise and execute path
        |
        v
Evaluate PRM parameters
        |
        v
Submit implementation + results
```
