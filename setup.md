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
Rebuild after adding files to `maps/`, `launch/` or `worlds/`.

## Run sim
```bash
ros2 launch rosbot_gazebo simulation.launch.py robot_model:=rosbot
ros2 run teleop_twist_keyboard teleop_twist_keyboard   # 2nd terminal
```

## Mapping
```bash
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true
```
In RViz, set Fixed Frame `map`, then add Map `/map` and LaserScan `/scan` (Best Effort).

Drive the whole world, return to the start, then save:
```bash
ros2 run nav2_map_server map_saver_cli -f /root/rss_ws/src/b31ys_path_planning/maps/sim_map
```

## Fixes
| Problem | Fix |
|---|---|
| `Could not find controller_interface` | Install ros2_control packages, re-run rosdep |
| `xhost: command not found` | Run it on the host, not in the container |
| `robot_model "" is not valid` | Add `robot_model:=rosbot` |
| `ign_ros2_control-system` plugin fails, robot won't move | Install `ros-humble-ign-ros2-control`, re-source |
| Hard-coded world path in launch file | Use `FindPackageShare('husarion_gz_worlds')` |
| Robot falls through floor in office world | Office floor is a thin mesh; use the default world |

Ignore `XDG_RUNTIME_DIR`, `libEGL dri2` and the segfault on Ctrl-C.

## To do
- [ ] Save SLAM map
- [ ] PRM: start from TF, goal from `/goal_pose`, safety margin, metrics
- [ ] Navigation launch: map_server + AMCL + PRM (remove static `map→odom` and office world)
- [ ] Path follower

*Setup and troubleshooting done with help from Claude (AI).*