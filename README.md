# frontier_explorer

Robot-agnostic, frontier-based autonomous exploration for ROS 2 and Nav2.
The robot drives itself to the boundary between known and unknown space until the whole
environment is mapped.

> **Status:** under development. The API and parameters may change.

## Requirements

`frontier_explorer` works with any robot that provides:

| Interface | Type | Default name |
|-----------|------|--------------|
| Occupancy grid map | `nav_msgs/msg/OccupancyGrid` topic | `/map` |
| Robot pose | TF transform from the map frame to the robot base frame | `map` → `base_link` |
| Navigation | `nav2_msgs/action/NavigateToPose` action server | `/navigate_to_pose` |

In practice, any SLAM package (for example `slam_toolbox`) together with Nav2 is enough.
All names are configurable.

Tested with:
- ROS 2 Jazzy
- Ubuntu 24.04

## Build

```bash
cd ~/ros2_ws/src
git clone https://github.com/Jasser000/frontier_explorer.git
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
```
## Usage

With your robot's SLAM and Nav2 already running:

```bash
ros2 launch frontier_explorer explore.launch.py
```

Copy `frontier_explorer/config/params.yaml`, adapt `robot_base_frame` and the other
interface names to your robot, then:

```bash
ros2 launch frontier_explorer explore.launch.py params_file:=/path/to/my_params.yaml
```

Launch arguments: `params_file`, `use_sim_time`, `namespace`, `log_level`
(`ros2 launch frontier_explorer explore.launch.py --show-args`).

## Parameters

| Parameter | Default | Description |
|-----------|---------|-------------|
| `map_topic` | `map` | `nav_msgs/OccupancyGrid` from SLAM |
| `global_frame` | `map` | Frame of the map and of the goals |
| `robot_base_frame` | `base_link` | Robot base frame, as in Nav2 |
| `navigate_to_pose_action` | `navigate_to_pose` | Nav2 action server |
| `planner_frequency` | `1.0` | Exploration loop rate [Hz] |
| `finish_after_empty_maps` | `3` | Map updates without frontiers before finishing |
| `progress_timeout` | `30.0` | Seconds without moving 0.1 m before a goal is abandoned |
| `blacklist_radius` | `0.5` | Goals this close to a failed one are skipped [m] |
| `free_threshold` | `25` | Occupancy values up to this count as free |
| `min_frontier_size` | `5` | Smaller frontiers are ignored [cells] |
| `distance_weight` | `1.0` | Cost per metre of path to the frontier |
| `size_weight` | `0.5` | Cost reduction per metre of frontier length |
| `min_goal_distance` | `0.75` | Goal cells closer to the robot are skipped [m] |
| `behavior_tree` | `""` | Nav2 behavior tree XML; empty = Nav2 default |
| `visualize` | `true` | Publish frontier markers on `~/frontiers` |

### Simulation demo

Requires `nav2_bringup` and the TurtleBot simulation packages:

```bash
ros2 launch frontier_explorer_demos sim_explore.launch.py robot:=tb3   # or tb4
```

Markers: add a MarkerArray display for `/frontier_explorer/frontiers` in RViz
(green = current goal, blue = candidate, red = blacklisted).

## License

Apache-2.0. See [LICENSE](LICENSE).
