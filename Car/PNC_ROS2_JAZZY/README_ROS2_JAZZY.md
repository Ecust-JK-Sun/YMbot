# PNC ROS2 Jazzy Port

This folder is a ROS2 Jazzy port of the original ROS1 `PNC` workspace.

## Build

```bash
cd /workspace/ros2_code/PNC_ROS2_JAZZY
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

The workspace currently builds these packages:

- `ros1_compat`: small compatibility headers used during the migration.
- `decomp_ros_msgs`: ROS2 `rosidl` version of the DecompROS messages.
- `decomp_ros_utils`: header-only subset used by the planner.
- `navi_map`: map helpers and point-cloud/map utility nodes.
- `front2end_search`: A*, Hybrid/Kino A*, JPS, RRT planning nodes.
- `controller`: pure-pursuit controller node.

## Main Launch

```bash
ros2 launch front2end_search navigation.launch.py
```

Useful arguments:

```bash
ros2 launch front2end_search navigation.launch.py start_costmap:=true controller:=true
```

If you are playing a ROS bag that publishes `/clock`, start with simulated time:

```bash
ros2 launch front2end_search navigation.launch.py use_sim_time:=true
```

If you are not playing a bag, keep the default `use_sim_time:=false`. Using simulated time without `/clock` can make RViz/Nav2 appear blank or stale.

## RViz

The default RViz config displays:

- `/map` with transient-local QoS, from `nav2_map_server`.
- `/global_costmap_node/costmap`
- `/local_costmap_node/costmap`
- `/astar_path`, `/jps_path`, `/kino_path`, `/rrt_path`

If RViz is blank, check:

```bash
ros2 topic list | grep -E 'map|costmap|astar'
ros2 topic echo /map --once
ros2 node list
```

The main flow remains:

```text
Nav2 map/costmap -> planning_server -> /astar_path -> controller_server -> /cmd_vel
```

## Notes

- The original `PNC` folder is unchanged.
- ROS1 XML `.launch` files are kept as reference; Jazzy uses the new `.launch.py` files.
- The code still uses a small ROS1-style compatibility layer so the existing algorithms can compile on ROS2 without a full rewrite to native `rclcpp`.
- `catkin_simple` is ignored with `COLCON_IGNORE`.
- `decomp_ros_utils` is migrated as a header-only utility package; the old ROS1 RViz display plugin sources are not built.
- `controller/config/controller_server.yaml` now logs finish error data to `/tmp/pnc_finish_error_log.txt` instead of the old absolute home path.
