# B31YS Group Project – Local Setup (ROS 2 Humble in Docker)

How to run the ROSbot simulation on your own Ubuntu PC instead of The Construct. These steps were tested on an **Ubuntu 24.04** host, using **ROS 2 Humble** inside a Docker container.

---

## 1. One-time host setup (on Ubuntu, NOT in the container)

```bash
# Allow the Docker container to open GUI windows (Gazebo, RViz).
# Re-run this after every reboot.
xhost +local:docker
```

> `xhost` is a host command. If you run it inside the container, you get `xhost: command not found`.

---

## 2. Create the container (first time only)

The workspace lives on the host at `~/University/semester1/rss_ws` and is mounted into the container at `/root/rss_ws`.

```bash
docker run -it --name rss_humble \
  --net=host --ipc=host \
  -e DISPLAY=$DISPLAY \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  --device /dev/dri \
  -v ~/University/semester1/rss_ws:/root/rss_ws \
  osrf/ros:humble-desktop-full bash
```

**Reopen the container later:**

```bash
docker start -ai rss_humble         # first terminal
docker exec -it rss_humble bash     # each extra terminal
```

**Run this in every new terminal inside the container:**

```bash
source /opt/ros/humble/setup.bash
cd /root/rss_ws
source install/setup.bash
```

---

## 3. Install dependencies (inside the container)

```bash
apt update
apt install -y \
  ros-humble-slam-toolbox \
  ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-teleop-twist-keyboard \
  ros-humble-ros2-control ros-humble-ros2-controllers \
  ros-humble-controller-interface ros-humble-hardware-interface \
  ros-humble-ign-ros2-control \
  ros-humble-ros-gz

cd /root/rss_ws
rosdep update
rosdep install --from-paths src --ignore-src -r -y --rosdistro humble
```

> **Tip:** if colcon says it can't find a package, for example `controller_interface`, install it as `ros-humble-` followed by the package name with `_` changed to `-`. For example, `controller_interface` becomes `ros-humble-controller-interface`.

---

## 4. Build

```bash
cd /root/rss_ws
colcon build --symlink-install
source install/setup.bash
```

**Rebuild after adding new files** to `maps/`, `launch/` or `worlds/`. `setup.py` only picks up new files at build time:

```bash
colcon build --symlink-install --packages-select b31ys_path_planning
source install/setup.bash
```

---

## 5. Run the simulation

```bash
ros2 launch rosbot_gazebo simulation.launch.py robot_model:=rosbot
```

- **`robot_model:=rosbot` is required.** Without it, the launch fails with `Argument "robot_model" provided value "" is not valid`.
- **This also opens RViz.** Add `rviz:=False` if you don't want it.
- **Useful arguments:** `gz_world:=<path to .sdf>` and `x:=`, `y:=`, `z:=`, `yaw:=` for the spawn pose. See all of them with:

  ```bash
  ros2 launch rosbot_gazebo simulation.launch.py --show-args
  ```

**Drive the robot from a second terminal:**

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

---

## 6. Mapping (SLAM), done in simulation with the default world

| Terminal | Command |
|---|---|
| 1 – Sim | `ros2 launch rosbot_gazebo simulation.launch.py robot_model:=rosbot` |
| 2 – SLAM | `ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true` |
| 3 – Drive | `ros2 run teleop_twist_keyboard teleop_twist_keyboard` |

**RViz settings:**

- Fixed Frame: `map`
- Add **Map** on `/map`
- Add **LaserScan** on `/scan`, with Reliability set to *Best Effort*
- Add **TF**

**Driving the map:** drive slowly around the whole world, then back to the start so the loop closes.

**Save the map** while SLAM is still running:

```bash
ros2 run nav2_map_server map_saver_cli -f /root/rss_ws/src/b31ys_path_planning/maps/sim_map
```

**Check it worked:**

- The terminal prints `Map saved successfully`.
- `sim_map.yaml` and `sim_map.pgm` exist in `maps/`.

Then rebuild (see step 4).

> **Do not use the group's navigation launch file while mapping.** It starts `map_server` and publishes a fixed `map→odom` transform. Both clash with slam_toolbox.

---

## 7. Problems we hit and how they were fixed

| Problem | Cause | Fix |
|---|---|---|
| `Could not find controller_interface` when building | ros2_control packages missing | Install the ros2_control packages from step 3, then re-run `rosdep` |
| `xhost: command not found` | Command run inside the container | Run `xhost +local:docker` on the host |
| `Argument "robot_model" ... is not valid` | No robot model given (the `ROBOT_MODEL_NAME` env var wasn't set) | Pass `robot_model:=rosbot` |
| `Failed to load system plugin [ign_ros2_control-system]` and spawner `waiting for /controller_manager/list_controllers`. The robot doesn't move. | `ign_ros2_control` not installed | `apt install ros-humble-ign-ros2-control ros-humble-ros-gz`, then re-source. If that's still not enough, `export IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib:$IGN_GAZEBO_SYSTEM_PLUGIN_PATH` |
| Launch file had a hard-coded `/home/<user>/...` world path | Path only exists on one person's machine | Use a package lookup (`FindPackageShare('husarion_gz_worlds')`) instead |
| `map_server`: `parameter 'yaml_filename' is not initialized` | No saved map given | Expected during mapping. Only needed for navigation, with the saved map's `.yaml` |
| `grep -r` doesn't find launch files in `install/` | `--symlink-install` uses symlinks | Use `grep -R` |
| Robot falls through the floor in `husarion_office.sdf` (z keeps decreasing; check with `ign model -m rosbot -p`) | The office world's floor is a thin mesh with no ground plane. It seems to have been made for Gazebo Classic. | **Decided to use the default world instead** |

**Harmless warnings you can ignore:**

- `XDG_RUNTIME_DIR not set`
- `libEGL warning: egl: failed to create dri2 screen`. If graphics break, try `export LIBGL_ALWAYS_SOFTWARE=1`.
- `diagnostic_updater: No HW_ID was set`
- A Gazebo `Segmentation fault` stack trace when you press Ctrl-C. It's the GUI crashing while it closes.
- `Failed loading controller` on one launch. This happens if an old sim is still running, so close everything and relaunch.

---

## 8. Status / next steps

- [x] Docker environment working
- [x] Simulation runs and the controllers load
- [x] Robot drives with teleop
- [ ] SLAM map of the default world saved (`maps/sim_map`)
- [ ] PRM planner adapted: start from TF, goal from `/goal_pose`, replanning, safety margin, metrics
- [ ] Navigation launch file: `map_server` (saved map) + AMCL + PRM + RViz. Remove the fixed `map→odom`, and remove the office `gz_world`.
- [ ] Path follower
- [ ] Real-robot map (lab)