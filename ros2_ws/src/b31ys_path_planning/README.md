# B31YS Assignment 2 — Path Planning

Welcome to **Assignment 2: Path Planning**.

This rosject contains two versions of the assignment depending on your programme.

Both assignments use the same ROS 2 simulation environment, including:

* ROSbot simulation in Gazebo;
* occupancy-grid map;
* RViz visualisation;
* laser scan and robot state;
* path publication on `/planned_path`;
* supplied path-following functionality.

Please follow **only the instructions corresponding to your programme**.

---

## Undergraduate Students — A* Path Planning

Undergraduate students should complete the **A*** path-planning assignment.

Your instructions are available in:

`README_UG.md`

Your main implementation file is:

`~/ros2_ws/src/b31ys_path_planning/b31ys_path_planning/a_star_planner_grid.py`

You will implement the missing **A*** search algorithm using the graph and ROS 2 infrastructure provided.

A complete BFS planner is supplied as an example.

---

## MSc Students — Probabilistic Roadmap

MSc students should complete the **Probabilistic Roadmap (PRM)** assignment.

Your instructions are available in:

`README_MSC.md`

Your main implementation file is:

`~/ros2_ws/src/b31ys_path_planning/b31ys_path_planning/prm_core.py`

You will implement the main components of a PRM planner, including free-space sampling, collision checking, roadmap construction and path planning.

The ROS 2 interface and simulation infrastructure are provided.

---

# Shared Simulation Environment

Both assignments use the same simulation.

Open a terminal and run:

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch b31ys_path_planning rosbot_wmap.launch.py
```

Keep this terminal running while working on the planner.

---

# Undergraduate Planner

```bash
source ~/ros2_ws/install/setup.bash

ros2 launch b31ys_path_planning a_star_planner.launch.py \
student_name:=YourName
```

---

# MSc Planner

```bash
source ~/ros2_ws/install/setup.bash

ros2 launch b31ys_path_planning prm_planner.launch.py \
student_name:=YourName
```

---

# Executing a Planned Path

```bash
source ~/ros2_ws/install/setup.bash

ros2 run b31ys_path_planning path_follower \
--ros-args -p use_sim_time:=true
```

The robot follows the path published on:

`/planned_path`

---

# Building After Code Changes

```bash
cd ~/ros2_ws

colcon build --packages-select b31ys_path_planning

source install/setup.bash
```

Run:

```bash
source ~/ros2_ws/install/setup.bash
```

in every new terminal.

---

## Undergraduate students

Follow `README_UG.md`.

Do not modify the MSc PRM files unless instructed.

## MSc students

Follow `README_MSC.md`.

Do not complete or modify the undergraduate A* task unless instructed.
