# `path_planner` - Optimistic D* + TEB Stack for BARN-like Indoor Navigation

This package provides a complete ROS1 Melodic `move_base` navigation stack for unknown, cluttered indoor spaces:
- Optimistic global planning (`unknown` treated as traversable)
- D* Lite-style global planner plugin for `move_base`
- TEB local planner tuned for tight corners and dense obstacles
- Lightweight simulation helpers (`map_revealer_node.py`, `ideal_odometry_node.py`)

## 1) Build and Run

From your catkin workspace root:

```bash
cd ~/barn_ws
catkin_make
source devel/setup.bash
```

Launch the full stack:

```bash
roslaunch path_planner move_base_barn.launch
```

Send a goal (RViz or CLI):
- RViz: use "2D Nav Goal" in `map` frame
- CLI example:
  ```bash
  rostopic pub /move_base_simple/goal geometry_msgs/PoseStamped \
    '{header: {frame_id: "map"}, pose: {position: {x: 6.0, y: 6.0, z: 0.0}, orientation: {w: 1.0}}}' -1
  ```

## 2) D* Global Planner Architecture

### Plugin integration with `move_base`
- Plugin file: `src/dstar_global_planner_plugin.cpp`
- Header: `include/path_planner/dstar_global_planner_plugin.h`
- Plugin manifest: `plugin_description.xml`
- `move_base` selection is set in `config/move_base_params.yaml`:
  - `base_global_planner: "path_planner/DStarGlobalPlanner"`

### How planning works
- The plugin implements `nav_core::BaseGlobalPlanner`.
- On each `makePlan(start, goal)` call:
  1. Converts start/goal world coordinates to costmap indices.
  2. Initializes D* Lite state (`g`, `rhs`, open list).
  3. Runs shortest path propagation from goal toward start.
  4. Extracts a path by repeatedly picking the best successor from current cell.
  5. Converts grid cells to `geometry_msgs/PoseStamped`.
  6. Returns plan to `move_base` and publishes a `nav_msgs/Path`.

### Optimistic unknown-space logic
- Global and local costmaps use:
  - `track_unknown_space: true`
  - `unknown_cost_value: 0`
- Inside the planner:
  - `allow_unknown: true`
  - unknown cells (`NO_INFORMATION`) are treated as traversable with configurable penalty:
    - `unknown_traversal_cost` (default configured as `1.2`)
- This lets the robot intentionally route through unexplored gray regions when that is the only viable progress direction.

## 3) Costmap and TEB Parameters (with tuning rationale)

### `config/costmap_common_params.yaml`
- `footprint` and `footprint_padding`:
  - Tight polygon approximates vehicle body.
  - Increase padding for safer clearance, reduce for tighter passage.
- `track_unknown_space: true` + `unknown_cost_value: 0`:
  - Enables exploration-style optimistic planning.
- `inflation_layer.inflation_radius: 0.85`:
  - Aggressive wall penalty to discourage hugging obstacles.
  - Increase radius for center-of-corridor behavior, decrease for tighter squeeze behavior.
- `inflation_layer.cost_scaling_factor: 3.5`:
  - Controls how fast obstacle cost drops with distance.
  - Higher value -> steeper cost near walls.

### `config/global_costmap_params.yaml`
- `rolling_window: true`, `static_map: false`:
  - Suitable for online-discovered maps.
- `width/height: 40m`, `resolution: 0.05`:
  - Large local world model with fine enough resolution for BARN-like turns.
- Plugins:
  - `ObstacleLayer` + `InflationLayer`.

### `config/local_costmap_params.yaml`
- `global_frame: odom` with rolling window:
  - Stable local control despite map updates.
- `update_frequency: 12.0`:
  - Fast updates to support reactive behavior.
- Local window `6m x 6m`:
  - Enough preview for short-horizon maneuvers.

### `config/teb_local_planner_params.yaml` (tight clutter focus)
- **Short horizon / high reactivity**
  - `dt_ref: 0.18`
  - `max_global_plan_lookahead_dist: 2.0`
  - Helps quickly re-shape trajectories around tight corners.
- **Conservative dynamics**
  - Low `max_vel_x` and bounded accelerations for safe maneuvering in clutter.
- **Strong obstacle avoidance**
  - `weight_obstacle: 140.0`
  - `weight_inflation: 35.0`
  - `obstacle_cost_exponent: 4.0`
  - Produces strong gradient away from near-collision trajectories.
- **Allow local deviation from global path**
  - `weight_viapoint: 0.15` (reduced intentionally)
  - Lets TEB depart from noisy/global optimistic route when necessary to survive narrow turns.
- **Parallel topology search**
  - `enable_homotopy_class_planning: true`
  - `max_number_classes: 4`
  - Evaluates alternate route classes around local obstacles.

### `config/move_base_params.yaml`
- `planner_frequency: 2.0`: replan often enough as map reveals.
- `controller_frequency: 12.0`: smooth local actuation updates.
- `clearing_rotation_allowed: false`: avoids aggressive spins in tight passages.
- Global plugin params:
  - `allow_unknown: true`
  - `unknown_traversal_cost: 1.2`
  - `lethal_cost_threshold: 253.0`

## 4) Simulation Utility Nodes

### `scripts/map_revealer_node.py`
- Publishes `/map` (`nav_msgs/OccupancyGrid`) in `map` frame.
- Internally stores:
  - Ground-truth hardcoded maze (`true_grid`)
  - Revealed map (`revealed_grid`) initialized to all unknown (`-1`)
- Subscribes to `/odom`; around current robot position:
  - reveals cells within `reveal_radius`
  - forces immediate free region within `robot_clear_radius`
- Result: map starts unknown and gradually becomes known as robot moves.

### `scripts/ideal_odometry_node.py`
- Subscribes to `/cmd_vel`.
- Integrates commanded velocity ideally (no noise/slip/dynamics).
- Publishes:
  - `/odom` (`nav_msgs/Odometry`)
  - TF transform `odom -> base_link`
- Useful for testing planner/controller interactions without a physics simulator.

## 5) Files Added in This Package

- `include/path_planner/dstar_global_planner_plugin.h`
- `src/dstar_global_planner_plugin.cpp`
- `plugin_description.xml`
- `launch/move_base_barn.launch`
- `config/costmap_common_params.yaml`
- `config/global_costmap_params.yaml`
- `config/local_costmap_params.yaml`
- `config/teb_local_planner_params.yaml`
- `config/move_base_params.yaml`
- `scripts/map_revealer_node.py`
- `scripts/ideal_odometry_node.py`

## 6) Practical Tuning Tips for BARN-style Courses

- If robot cuts too close to walls:
  - Increase `inflation_radius` and/or `weight_obstacle`.
- If robot refuses narrow valid gaps:
  - Decrease `inflation_radius`, `min_obstacle_dist`, or `weight_inflation`.
- If robot oscillates in forks:
  - Reduce `max_number_classes` or increase `selection_cost_hysteresis`.
- If global plan is too optimistic through unrevealed voids:
  - Increase `unknown_traversal_cost` (e.g., 1.5 to 2.5).
- If robot over-commits to global path and gets stuck:
  - Reduce `weight_viapoint` further.
