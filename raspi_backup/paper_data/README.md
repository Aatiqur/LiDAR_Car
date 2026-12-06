# `paper_data/` Dataset Specification & Data Dictionary

Dataset for the real-robot study:
**"Execution-Aware Global Path Planner Selection for Reliable Navigation of a Low-Cost ROS 2 Differential-Drive Robot in Narrow Indoor Spaces"**

## Conventions & Pre-Registered Rules
- **Canonical Units (stored in CSV/JSON/NPZ)**: metres (`m`), seconds (`s`), radians (`rad` — degrees are converted to radians before storage), volts (`V`), ratios/fit scores (`0–1`), empty string `""` when unknown/unavailable (**never** `0`).
- **Coordinate Frames**:
  - `map`: fixed room map (`room_map_s308`, `0.05 m/cell`) localized via AMCL.
  - `odom`: continuous dead-reckoning / wheel+IMU EKF odometry frame.
  - `base_link`: robot chassis frame (`+x` forward; rear-wheel drive; footprint `x ∈ [-0.04, 0.235] m`, `y ∈ [-0.135, 0.135] m`; wheelbase `0.232 m`).
- **Timestamps & Keys**: Every CSV/JSON record carries `session_id`, `trial_id` (when within a trial), `ros_time` (ROS clock s), and `wall_time` (ISO-8601 local+TZ timestamp).
- **Pre-Registered Trial Success Definition**:
  `result = "success"` iff **ALL THREE** hold:
  1. `nav_result == "Reached goal"` (Nav2 `NavigateToPose` succeeded), AND
  2. `tape_err_m <= 0.12` (tape-measured Euclidean position error $\le 12\text{ cm}$), AND
  3. `manual_help == "no"` (zero manual intervention/pushing).
  - Never delete saved trials; mark protocol/hardware-invalidated runs `result = "void"` with non-empty `void_reason`.
  - Discarded runs (unsaved pre-Save aborts) are appended to `discarded.csv` so discards are auditable.
- **Note on Dynamic Replanning (`bt_gap_replan.xml`)**:
  During execution, Nav2 may replan periodically with the selected plugin (especially RRT/RRT*). `candidates.csv` + `paths/<trial_id>.json` record the exact `t=0` scored plans and `plan_costmap.npz`, while `/plan` updates during driving are logged to `events.csv` (`replan`) and summarized via `replan_count`, `plan_dev_mean_m`, and `plan_dev_max_m` in `trials.csv`.

---

## Directory Layout
```text
paper_data/
  sessions.csv                # Moment A: one row per session (hardware, map, param hashes)
  session_checks.csv          # Moment A: 4 mandatory pre-session checks
  trials.csv                  # Moments B + F: one row per saved trial
  candidates.csv              # Moment C: 6 rows per trial (1 per planner at t=0)
  events.csv                  # Moment E: event timeline across trials
  timeseries/<trial_id>.csv   # Moment D: 10 Hz continuous telemetry (start through full stop)
  paths/<trial_id>.json       # Moment C+F: candidate plans, start_pose, unmapped_points, driven_path
  costmaps/<trial_id>/*.npz   # Moment C+E: compressed int16 grid costmaps (plan_costmap + event snapshots)
  photos/                     # Moment A: arena and obstacle layout reference photos
  discarded.csv               # Moment F: auditable log of discarded runs
  README.md                   # This data dictionary
```

---

## 1. `sessions.csv` (Moment A)
| Column | Unit / Type | Source / Computation |
|---|---|---|
| `session_id` | string | Unique `sess_YYYYMMDD_HHMMSS` created on session start or config change |
| `ros_time` | s | ROS clock seconds |
| `wall_time` | ISO-8601 | Wall-clock timestamp with timezone |
| `date` | YYYY-MM-DD | Session date |
| `operator` | string | Operator name |
| `room_arena` | string | Room & arena description (e.g. Room S308) |
| `arena_photo` | rel path | Photo saved under `photos/` |
| `floor_type` | string | Floor surface description |
| `lighting` | string | Room lighting description |
| `map_file` | path | Active map YAML path (`room_map_s308.yaml`) |
| `map_yaml_sha256` | hex | SHA-256 of map YAML |
| `map_pgm_sha256` | hex | SHA-256 of map PGM image |
| `nav2_yaml_sha256` | hex | SHA-256 of `nav2_params_multi.yaml` |
| `bt_xml_sha256` | hex | SHA-256 of `bt_gap_replan.xml` |
| `bridge_node_sha256` | hex | SHA-256 of `bridge_node.py` |
| `firmware_version` | string | ESP32/bridge identifier |
| `git_commit` | string | Short git SHA if inside git repo |
| `footprint_m` | m | `[-0.04,0.235]x[-0.135,0.135]` in `base_link` |
| `wheel_base_m` | m | `0.232` |
| `m_per_tick` | m/tick | Operator/config encoder calibration value |
| `odom_scale` | ratio | `1.0997` calibrated wheel odometry multiplier |
| `battery_volts_scale` | string | ADC voltage scaling tag |
| `pwm_min`, `pwm_kick`, `pwm_limit` | int (0-255) | Active motor PWM limits from `/motor_tuning` |
| `battery_pack_type` | string | Battery chemistry/cell pack description |
| `full_charge_v` | V | Full-charge pack voltage |
| `routes_json` | JSON | Serialized route list (`R1-R8`, `H1-H2`, custom) |
| `obstacle_layouts_json` | JSON | Measured layout descriptions & photos |
| `param_hash` | hex (16 chars) | SHA-256 prefix over weights, YAML, BT XML, PWM, IMU cal |
| `notes` | string | Operator session notes |

## 2. `session_checks.csv` (Moment A)
Trials cannot start unless all 4 `check_type` values pass (`passed == True`) for the active `session_id`:
- `gyro_30s`: 30 s stationary `/imu` yaw drift; threshold `< 1.0 deg` (`0.017453 rad`).
- `odom_1m`: 1.00 m straight tape drive (`/odom` distance vs tape); threshold `<= 0.08 m`.
- `spin_360`: 360 deg turn (integrated `/imu` + AMCL yaw vs actual turn); threshold `<= 0.2618 rad` (`15 deg`).
- `localization`: `/localize` laser-to-map fit score at START; threshold `>= 0.80`.

Columns: `check_id`, `session_id`, `ros_time`, `wall_time`, `check_type`, `passed`, `measured_value` (`rad`/`m`/`0-1`), `reference_value`, `threshold`, `details_json`, `operator`.

## 3. `trials.csv` (Moments B + F)
- **Identification & Protocol**: `trial_id`, `session_id`, `ros_time`, `wall_time`, `order_idx` (1-based index in randomized queue), `queue_seed`, `cell_run_no`, `batch`, `route`, `route_code` (`R1..R8`, `H1..H2`), `start_label`, `via_label`, `goal_label`, `on_tape_mark` (`yes`/`no`).
- **Poses (`map` frame, `m` and `rad`)**: `map_start_x_m`, `map_start_y_m`, `map_start_yaw_rad`, `map_via_x_m`, `map_via_y_m`, `map_goal_x_m`, `map_goal_y_m`, `map_goal_yaw_rad`.
- **Condition & Mode**: `condition` (`none|static_unmapped|moving_obstacle|gap`), `gap_width_m` (`m`), `layout_id`, `fault_type`, `mode` (`selector` or Nav2 plugin ID), `planner`, `selector_version`, `selector_weights_json`.
- **Pre-trial Health & Hardware (Moment B)**: `battery_v_before` (`V`), `battery_v_after` (`V`), `pwm_min`, `pwm_kick`, `pwm_limit`, `tune_frozen`, `param_hash`, `fit0` (`0-1`), `cov0_x_m`, `cov0_y_m`, `cov0_yaw_rad` (`sqrt(cov[35])`), `pi_load_1m_0`, `pi_temp_c_0` (`C`), `scan_hz_0` (`Hz`), `odom_hz_0` (`Hz`).
- **Outcome & Execution Metrics (Moment F)**:
  - `result` (`success|fail|void`), `nav_result` (Nav2 completion label), `duration_s` (`s`), `driven_m` (`m`, summed AMCL step distance), `plan_m` (`m`, selected plan length), `odom_m` (`m`, encoder odom travel), `amcl_final_pos_err_m` (`m`), `amcl_final_yaw_err_rad` (`rad`), `tape_err_m` (`m`, abs Euclidean error measured by tape), `tape_yaw_err_rad` (`rad`), `fit_end`, `cov_end_x_m`, `cov_end_y_m`, `cov_end_yaw_rad`.
  - Fault/recovery/dynamics: `t_fault_injected_s`, `detection_time_s`, `recovery_time_s`, `recoveries` (from Nav2 feedback), `longest_stall_s` (`s`), `stalls_over_5s` (count of stalls `> 5 s`), `total_spin_s` (`s` where `|w| > 0.4` & `|v| < 0.03`), `min_laser_m`, `min_unmapped_m`, `cm_events` (collision monitor non-`none` transitions), `replan_count` (`/plan` changes), `plan_dev_mean_m`, `plan_dev_max_m` (deviation vs `t=0` plan).
  - Chosen candidate features: `chosen_risk`, `chosen_len_m`, `chosen_clear_m`, `chosen_clear_mean_m`, `chosen_highcost_m`, `chosen_highcost_frac`, `chosen_turn_rad`, `chosen_sharp_rad`, `chosen_narrow_cells`, `chosen_plan_ms`, `n_candidates`.
  - Operator labels: `cause` (`none|planner_path|controller|localization|motor_battery|unmapped_obstacle|moving_obstacle|operator|other`), `manual_help` (`yes|no`), `void_reason`, `notes`.

## 4. `candidates.csv` (Moment C)
Six rows per trial (`GridBased`, `Dijkstra`, `ThetaStar`, `HybridAStar`, `RRT`, `RRTStar`), identically recomputable via `scripts/recompute_candidates.py` from `paths/<trial_id>.json` + `costmaps/<trial_id>/plan_costmap.npz`:
- `session_id`, `trial_id`, `ros_time`, `wall_time`, `batch`, `param_hash`, `route`, `condition`, `active_mode`, `active_planner`, `trial_result`.
- `planner_id`, `planner_name`, `chosen`, `chosen_reason`, `plan_ok`, `plan_ms`.
- Geometry & costmap features (computed on `0.05 m` / `0.10 m` resampled polylines, clearance capped at `0.50 m`):
  - `length_m`, `clear_map_m` (min distance to static map walls), `clear_live_m` (min distance to `unmapped_points`), `clearance_m` (`min(clear_map_m, clear_live_m)`), `clear_mean_m`.
  - `highcost_m` (`m` of path with global cost `>= 50/100`), `highcost_frac`, `max_cost`, `mean_cost`.
  - `turn_rad` (sum `|Δθ|`), `sharpest_rad` (`max |Δθ|`), `initial_turn_rad` (`|θ_0 - yaw_start|`), `narrow_cells` (count of `0.05 m` path samples with `clearance < 0.185 m`, i.e., footprint half-width `0.135 m + 0.05 m`).
- Risk decomposition: `risk` = `r_clear + r_highcost + r_turn + r_length + r_time`, plus artifact links `costmap_npz`, `path_json`.

## 5. `events.csv` (Moment E)
One row per real-time event (`t_trial_s` in seconds since trial start, pose in `map` frame):
- Event types: `trial_start`, `replan` (`value_1=new_len_m`, `value_2=dev_max_m`), `path_invalid`, `planner_fail`, `controller_no_progress`, `mppi_fail`, `recovery_started`, `recovery_ended`, `recovery_log`, `cm_state` (`value_1=prev`, `value_2=new`), `stall_start`, `stall_end`, `spin_start`, `spin_end`, `localization_lost`, `localization_recovered`, `moving_obs_enter`, `moving_obs_leave`, `moving_obs_manual_cue`, `manual_help`, `fault_injected`, `fault_cleared`, `operator_stop`, `timeout`, `trial_reached_goal`, `trial_failed`.
- `costmap_npz`: relative path to compressed local costmap snapshot (`costmaps/<trial_id>/evt_*.npz`) captured at stall, recovery, localization loss, or failure events (up to 15 per trial).

## 6. `timeseries/<trial_id>.csv` (Moment D, 10 Hz)
Sampled every `0.10 s` by `Lab.tick()` from GO until post-stop settling completes:
- Time: `session_id`, `trial_id`, `t_s`, `ros_time`, `wall_time`.
- Poses: `map_x_m`, `map_y_m`, `map_yaw_rad` (`map` AMCL); `odom_x_m`, `odom_y_m`, `odom_yaw_rad` (`odom` raw); `ekf_x_m`, `ekf_y_m`, `ekf_yaw_rad` (`/odometry/filtered`).
- Velocity & Actuation: `cmd_v_mps`, `cmd_w_rps` (`/cmd_vel`), `meas_v_mps`, `meas_w_rps` (`/odom`), `ticks_l`, `ticks_r` (`/encoder`), `pwm_l`, `pwm_r` (`/motor_pwm`), `imu_gz_rps` (`/imu`).
- Laser & Obstacles (`base_link` robot-oriented sectors, accounting for 180 deg mounted lidar): `laser_min_m`, `laser_front_m`, `laser_left_m`, `laser_right_m`, `laser_rear_m`, `unmapped_min_m`, `unmapped_count`.
- Local Costmap (`odom`): `footprint_max_cost`, `ahead_03m_cost`.
- Localization & Nav2: `fit` (laser-map match score), `cov_x_m`, `cov_y_m`, `cov_yaw_rad` (`/amcl_pose`), `dist_remaining_m`, `recoveries`, `eta_s`, `cm_action` (`/collision_monitor_state`), `ctrl_hz`, `load_1m`.
