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
## License

Apache-2.0. See [LICENSE](LICENSE).
