# frontier_explorer

Robot-agnostic, frontier-based autonomous exploration for ROS 2 and Nav2.
The robot drives itself to the boundary between known and unknown space until the whole
environment is mapped.

![TurtleBot4 exploring an unknown depot: the map grows as the robot drives to frontiers](docs/media/exploration.gif)

*TurtleBot4 in simulation, 20x speed. Green: current goal, blue: other frontiers, pink:
planned path.*

> **Status:** version 0.1, under development. The API and parameters may change.

## Try it

With Docker, no ROS installation needed:

```bash
git clone https://github.com/Jasser000/frontier_explorer.git
cd frontier_explorer
RVIZ=True docker compose up demo
```

See [Docker](#docker) for the options, or [Simulation demo](#simulation-demo) to run it
without Docker.

## Features

- **Works with any robot** that runs SLAM and Nav2: every topic, frame and action name is
  a parameter. Tested with TurtleBot3 and TurtleBot4 using the same configuration.
- **Does not get stuck:** goals that fail or make no progress are blacklisted, and the
  robot replans as soon as a frontier is revealed.
- **Tunable goal selection:** distance, frontier size and optional information gain,
  with goals kept away from obstacles and inside an optional boundary polygon.
- **Remote control:** start, pause and stop services, and a status topic.
- **Finishes the job:** optionally returns to the start pose and saves the map.
- **Integrates like a Nav2 server:** a composable lifecycle node.

## How it works

```mermaid
flowchart LR
    SLAM -- "/map" --> E[frontier_explorer]
    TF -- "map → base_link" --> E
    E -- "NavigateToPose goal" --> Nav2
    Nav2 -- "result" --> E
```

A frontier is a free map cell next to an unknown one. On every cycle the node groups the
frontier cells into clusters, scores each cluster, and sends the best one to Nav2. When no
frontier is left, the map is complete.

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

Launch arguments: `params_file`, `use_sim_time`, `namespace`, `log_level`, `autostart`
(`ros2 launch frontier_explorer explore.launch.py --show-args`).

### Lifecycle

`frontier_explorer` is a lifecycle node. The launch file starts a Nav2 lifecycle manager
that configures and activates it. To do this yourself, launch with `autostart:=false`:

```bash
ros2 lifecycle set /frontier_explorer configure
ros2 lifecycle set /frontier_explorer activate
```

### Simulation demo

Requires `nav2_bringup` and the TurtleBot simulation packages:

```bash
ros2 launch frontier_explorer_demos sim_explore.launch.py robot:=tb3   # or tb4
```

RViz opens with the frontiers visible (green = current goal, blue = candidate, red =
blacklisted). Use `rviz_config_file:=...` for your own view.

## Docker

No ROS installation needed, only Docker with the compose plugin:

```bash
git clone https://github.com/Jasser000/frontier_explorer.git
cd frontier_explorer
docker compose up demo
```

This builds the `demo` image the first time (about 6 GB), then starts a headless
TurtleBot3 simulation with SLAM, Nav2 and the explorer. The containers use the host
network, so `ros2 topic list` and RViz on the host see them.

| Variable | Default | Effect |
|----------|---------|--------|
| `ROBOT` | `tb3` | `tb3`, or `tb4` for a larger world (downloads its model from Gazebo at every start) |
| `RVIZ` | `False` | `True` opens RViz from the container (Linux: run `xhost +local:` first; WSL2 works as is) |
| `ROS_DOMAIN_ID` | `0` | ROS 2 domain of the containers |

Example: `RVIZ=True docker compose up demo`.

On a robot that already runs SLAM and Nav2, the `core` image contains only the explorer:

```bash
EXPLORER_PARAMS=/path/to/my_params.yaml docker compose up explorer
```

## Services and topics

All names are relative to the node, e.g. `/frontier_explorer/start`.

| Name | Type | Description |
|------|------|-------------|
| `~/start` | `std_srvs/srv/Trigger` | Start exploring, or resume after `~/pause` |
| `~/pause` | `std_srvs/srv/Trigger` | Stop driving, keep the blacklist and start pose |
| `~/stop` | `std_srvs/srv/Trigger` | Stop and go back to idle |
| `~/status` | `frontier_explorer_msgs/msg/ExplorationStatus` | State, frontier count, known area, elapsed time |
| `~/frontiers` | `visualization_msgs/msg/MarkerArray` | Frontier markers for RViz |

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
| `start_immediately` | `true` | Start exploring on startup; `false` waits for `~/start` |
| `return_to_home` | `false` | Drive back to the start pose when done |
| `save_map_on_finish` | `false` | Save the map through `map_saver_service` when done |
| `map_save_path` | `""` | Output path without extension |
| `map_saver_service` | `map_saver/save_map` | nav2_map_server `SaveMap` service |
| `use_costmap` | `false` | Keep goals out of the Nav2 costmap inflation |
| `costmap_topic` | `global_costmap/costmap` | Costmap as `nav_msgs/OccupancyGrid` |
| `costmap_max_cost` | `70` | Highest acceptable cost (0..100; inscribed = 99) |
| `information_gain_weight` | `0.0` | Cost reduction per m² of unknown area near the goal; 0 = off |
| `information_gain_radius` | `1.0` | Radius for counting unknown cells [m] |
| `boundary` | none | Polygon `[x1, y1, x2, y2, x3, y3, ...]` in `global_frame` [m]; frontiers outside are ignored |

## License

Apache-2.0. See [LICENSE](LICENSE).
