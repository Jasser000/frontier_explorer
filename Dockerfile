# syntax=docker/dockerfile:1
#
# Two images from one file:
#   core  frontier_explorer and its messages, for a robot that already runs SLAM and Nav2
#   demo  core + Gazebo, the TurtleBot simulations and RViz, to try it without a robot
#
#   docker build --target core -t frontier_explorer:core .
#   docker build --target demo -t frontier_explorer:demo .
#
# Dependencies are installed in their own stages, from the package manifests only, so
# editing source code never invalidates the (large) dependency layers.

ARG ROS_DISTRO=jazzy

# --- core-deps: dependencies of the explorer ---------------------------------
FROM ros:${ROS_DISTRO}-ros-base AS core-deps
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
WORKDIR /ws

COPY frontier_explorer_msgs/package.xml src/frontier_explorer_msgs/
COPY frontier_explorer/package.xml src/frontier_explorer/
RUN apt-get update \
    && rosdep update --rosdistro "${ROS_DISTRO}" \
    && rosdep install --from-paths src --ignore-src -y \
       -t buildtool -t build -t build_export -t buildtool_export -t exec \
    && rm -rf /var/lib/apt/lists/*

COPY docker/entrypoint.sh /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]

# --- demo-deps: + dependencies of the simulation demos -----------------------
FROM core-deps AS demo-deps

COPY frontier_explorer_demos/package.xml src/frontier_explorer_demos/
RUN apt-get update \
    && rosdep install --from-paths src --ignore-src -y \
       -t buildtool -t build -t build_export -t buildtool_export -t exec \
    && rm -rf /var/lib/apt/lists/*

# --- core: the explorer, built -----------------------------------------------
FROM core-deps AS core

COPY frontier_explorer_msgs src/frontier_explorer_msgs
COPY frontier_explorer src/frontier_explorer
RUN source "/opt/ros/${ROS_DISTRO}/setup.bash" \
    && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
    && rm -rf build log

CMD ["ros2", "launch", "frontier_explorer", "explore.launch.py"]

# --- demo: the explorer from core, plus the demos ----------------------------
FROM demo-deps AS demo

COPY --from=core /ws/install /ws/install
COPY frontier_explorer_demos src/frontier_explorer_demos
RUN source /ws/install/setup.bash \
    && colcon build --packages-select frontier_explorer_demos \
       --cmake-args -DBUILD_TESTING=OFF \
    && rm -rf build log

CMD ["ros2", "launch", "frontier_explorer_demos", "sim_explore.launch.py", \
     "robot:=tb3", "headless:=True", "use_rviz:=False"]
