# CLAUDE.md

Guidance for Claude Code (claude.ai/code) when working in this repository.

## What it is

Ray* plans the k shortest non-homotopic (topologically distinct, locally
shortest) paths on a 2D occupancy grid. Paper: Yang, Huang, Wang, Xiong,
"Tree-based Representation of Locally Shortest Paths for 2D k-Shortest
Non-homotopic Path Planning", ICRA 2024.

- Branch `ros2` (default, version 0.3.0): rewrite for ROS 2 Humble/Jazzy with
  exact geometry, actions, RViz panel and tests.
- Branch `main` (June 2024): the ROS 1 `nav_core` global planner of the paper.

## Build and run

```bash
colcon build --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DRAYSTAR_BUILD_PROFILING=ON
ros2 launch raystar raystar_demo.launch.py start_rviz:=false   # map server + planner
colcon test && colcon test-result --verbose
```

## Architecture

- `raystar_interfaces`: actions `PlanRaystarPaths` (top K or all within a
  length), `PlanRaystarGoalSet` (several goals, one tree),
  `BuildRaystarTransitionGraph`; service `GetRaystarPaths`; `MapStatus`.
- `raystar/src/polymap*.cpp`: grid to simplified polygons, constrained Delaunay
  triangulation (CGAL), visibility regions.
- `raystar/src/raystar_core_planning.cpp`: the search. A tree node is a turning
  vertex with its scoped visibility region; each gap of the region is a child;
  a goal inside the region closes a path.
- `raystar/src/raystar_node*.cpp`: ROS node, cached map, limits, markers.
- `raystar_rviz_plugins`: the RViz panel.
- Core coordinates are grid units: cell (x, y) covers [x, x+1] x [y, y+1].

## Docker (replication)

- `Dockerfile`, `docker/run_demo.sh`: ROS 2 demo without display.
  `docker/run_tests.sh`: upstream tests.
- `docker/Dockerfile.ros1`, `docker/run_demo_ros1.sh`: the 2024 ROS 1 version.
- `docker/bench/reference.hpp`: independent checks (exact enumeration of taut
  paths, homotopy words, grid A* over homotopy words). It uses no Ray* code.
- `docker/fetch_map.sh`: the authors' 600 x 600 map and figures, from the
  sources of arXiv:2207.13604. `docker/prepare_map.py` inflates it by 0.8 m.
- `docker/COLCON_IGNORE` keeps `docker/bench` out of colcon workspaces.
