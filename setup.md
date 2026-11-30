# Local Setup (ROS 2 Humble in Docker, Ubuntu 24.04 host)

## Host (once per boot)
```bash
xhost +local:docker
```

## Create container (first time)
```bash
docker run -it --name rss_humble --net=host --ipc=host \
  -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix --device /dev/dri \
  -v ~/University/semester1/rss_ws:/root/rss_ws \
  osrf/ros:humble-desktop-full bash
```
Reopen: `docker start -ai rss_humble`. Extra terminals: `docker exec -it rss_humble bash`

Run this in every terminal:
```bash
source /opt/ros/humble/setup.bash && cd /root/rss_ws && source install/setup.bash
```

## Install + build
```bash
apt update && apt install -y ros-humble-slam-toolbox ros-humble-navigation2 \
  ros-humble-nav2-bringup ros-humble-teleop-twist-keyboard ros-humble-ros2-control \
  ros-humble-ros2-controllers ros-humble-ign-ros2-control ros-humble-ros-gz
rosdep update && rosdep install --from-paths src --ignore-src -r -y --rosdistro humble
colcon build --symlink-install && source install/setup.bash
```

## Mapping (default world)
```bash
ros2 launch rosbot_gazebo simulation.launch.py robot_model:=rosbot
ros2 launch b31ys_path_planning slam.launch.py use_sim_time:=true
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```
Drive slowly; press `c` / `x` in teleop to slow turning / driving. Fast turns smear the map.

Save while SLAM is still running:
```bash
ros2 run nav2_map_server map_saver_cli -f /root/rss_ws/src/ros2_ws/src/b31ys_path_planning/maps/sim_map
```
Then rebuild.

## Navigation (sim + map + AMCL + PRM + RViz)
```bash
ros2 launch b31ys_path_planning navigation.launch.py
ros2 launch b31ys_path_planning navigation.launch.py num_samples:=1500 k_neighbours:=15
```
The second form overrides the PRM parameters. Write `robot_radius` as a decimal (e.g. `0.18`).

## Package files
| File | Purpose |
|---|---|
| `config/slam.yaml` | slam_toolbox params; top key matches node name `slam` |
| `config/amcl.yaml` | AMCL params; initial pose 0,0,0 |
| `config/assignment.rviz` | Default RViz layout. Save changes to the `src` copy, then rebuild |
| `maps/sim_map.*` | Saved SLAM map |

- All configs use `/scan`, not `/scan_filtered`.
- `setup.py` installs `config/*`, `maps/*` and `launch/*.launch.py`.

## Fixes
| Problem | Fix |
|---|---|
| `Could not find controller_interface` | Install ros2_control packages, re-run rosdep |
| `xhost: command not found` | Run it on the host, not in the container |
| `robot_model "" is not valid` | Add `robot_model:=rosbot` |
| `ign_ros2_control-system` plugin fails, robot won't move | Install `ros-humble-ign-ros2-control`, re-source |
| Office world: robot falls through floor | Thin mesh floor with no ground plane; use the default world |
| `Parameter file path is not a file` | File missing from `install/`. Check the name (`.yaml` not `.yml`) and the `setup.py` glob, then rebuild |
| `error: can't copy ... doesn't exist` | Stale symlink after renaming or deleting a file. Run `rm -rf build/b31ys_path_planning install/b31ys_path_planning`, then rebuild |
| Nav: robot starts in the wrong place on the map | Spawn with the same default pose used when mapping |

Ignore `XDG_RUNTIME_DIR`, `libEGL dri2`, the RViz GLSL error, the min laser range warning and the segfault on Ctrl-C.
