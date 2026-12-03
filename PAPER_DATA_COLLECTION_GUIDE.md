# Research Paper Data Collection Plan & Experimental Protocol

> **Paper:** *Execution-Risk-Aware Adaptive Global Planner Selection for Reliable Navigation of a Low-Cost Differential-Drive Robot in Constrained Indoor Environments* (CUET EEE Proposal — `finalll.pdf`)  
> **Hardware Platform:** Raspberry Pi 5 (ROS 2 Jazzy + Nav2) · ESP32 + L298N · RPLIDAR A1 (`180°` reversed) · MPU6050 IMU · `374 CPR` Wheel Encoders  
> **Reference Static Map:** Saved yesterday from the RViz2 SLAM web server (`room_map.pgm` + `room_map.yaml` in `~/maps/` on `shourv-pi`, `0.05 m/cell`)

---

## 1. Big Picture: Mapping Proposal Aims (`finalll.pdf`) to Real Robot Data

Your proposal defines **four specific aims**, and each aim requires a distinct dataset so your final paper separates **planning performance**, **localization/EKF recovery**, and **online adaptive selection**:

| Paper Stage | Proposal Aim (`finalll.pdf`) | Core Question Your Data Must Answer | Primary Output File(s) |
|---|---|---|---|
| **Stage 0** | Hardware & Map Standardization | Are wheels, IMU drift, battery voltage, and `room_map` calibrated enough not to corrupt planner/localization results? | `calibration_baseline.csv`, `room_map.{pgm,yaml}` |
| **Stage 1** | Aim (i) + Risk Model Training | How do `A*`, `Dijkstra`, `Theta*`, `Hybrid A*`, `RRT`, `RRT*` perform under identical Nav2 settings, and which path features predict failure? | `trials_planners.csv` + per-run trajectories (`10 Hz`) |
| **Stage 2** | Aim (ii) & Aim (iii) | When does AMCL fail (symmetry, occlusion, Kidnapped Robot), how accurate is Encoder+IMU EKF during failure, and how fast does auto-recovery lock back in? | `localization_faults.csv` + `rosbag2` (`/amcl_pose`, `/odom`, `/odometry/filtered`, `/imu`, `/scan`) |
| **Stage 3** | Aim (iv) Integrated Evaluation | Does your trained **Execution-Aware Selector + EKF/Recovery** outperform the best single fixed planner on **unseen routes** with static/moving obstacles and faults? | `trials_unseen_eval.csv` |

---

## 2. How Yesterday's Saved `room_map` Fits In

When you clicked **Save** in the SLAM web server (`slam_live_server.py`), it exported two files into `~/maps/` on the Raspberry Pi (default name `room_map.pgm` and `room_map.yaml`, `0.05 m/cell` resolution, trinary occupancy grid).

### Why that saved map is essential for the paper
1. **Controlled Static Baseline:** All 6 global planners (`A*`, `Dijkstra`, `Theta*`, `Hybrid A*`, `RRT`, `RRT*`) and `AMCL` must run on the **exact same `0.05 m` occupancy grid** (`room_map.yaml`), otherwise differences in map noise between runs confound planner comparisons.
2. **Route Reproducibility:** Fixed `(x, y, yaw)` coordinates of `START`, narrow doorways/corridors, and `GOAL` points are defined in `room_map`'s `map` frame.
3. **Never Run SLAM Toolbox and Nav2 Simultaneously:** `slam_toolbox` is only for mapping (`start_slam_web.sh`). Once `room_map` is saved and verified, all paper experiments run under **Nav2 + AMCL** (`start_all.sh` / `/lab`) using `room_map` as the frozen static map.

### First check when Raspberry Pi reconnects (before taking trials)
- Inspect `~/maps/room_map.pgm` and `~/maps/room_map.yaml` visually in the `/lab` UI:
  - Are walls sharp and aligned (no double walls or skewed corners from wheel slip)?
  - Is the room closed around your test routes (`>= 40 cm` gaps where the `27 × 27 cm` chassis must pass)?
  - Confirm `room_map` shows `>= 90%` laser fit when clicking **Auto-localize** with the robot placed at physical `START`.

---

## 3. Master Data Dictionary: What Data to Take, How, and Why

### Stage 0 — Hardware Calibration & Map Baseline (Take Once + Quick Pre-Session Check)

| Data Field | Units / Format | How to Collect | Why Taking This Data (Paper Justification) |
|---|---|---|---|
| **Battery pack open-circuit & loaded voltage** | `V` (e.g., `8.4 V` / `14.0 V`) | Multimeter before session + before/after blocks of trials (`Battery V` box) | Proves motor stall was not caused by battery sag (`< 7.6 V` on 2S stalled the left wheel in `run.pdf`); proves controlled test conditions. |
| **PWM calibration table** | `pwm_min`, `pwm_kick`, `pwm_limit` | From `/motor_tuning` + encoder spin check (`ROBOT_RUNBOOK_AND_PLAN.md`) | Documents low-cost hardware actuation deadband (`MOTOR,L,R` thresholds) in the robot setup section. |
| **Static IMU yaw drift** | `deg/min` | Leave robot stationary `60 s` after ESP32 `~40 s` boot calibration; log `/imu` & `/odom` yaw | Quantifies yaw-drift noise floor (`~0.00°/min` stationary after drift fix vs raw uncalibrated drift). |
| **Encoder odometry scale error** | `%` error over `1.0 m` / `2.0 m` straight & `360°` spin | Drive `2.0 m` straight along floor tape & rotate `360°`; compare `/odom` vs tape/protractor | Quantifies open-loop dead-reckoning baseline error before EKF fusion (`ODOM_SCALE = 1.0997`). |
| **Saved `room_map` metadata** | `width × height` cells, `0.05 m/cell`, `m²` mapped area, wall-fit `%` | Read `~/maps/room_map.yaml` + `/lab` Auto-localize laser fit score | Reports test-arena dimensions, grid resolution, and map fidelity in Methodology. |

---

### Stage 1 — Global Planner Comparison & Risk-Model Training Dataset (`Aim i` & `Risk Model`)

Run all **6 planners** (`A*`, `Dijkstra`, `Theta*`, `Hybrid A*`, `RRT`, `RRT*`) on **3–5 fixed routes** of increasing difficulty inside your mapped room (e.g., **R1 Open**, **R2 Narrow Turn / Corridor**, **R3 Tight `~40 cm` Chicane / S-curve**).

#### A. Candidate Path Features (Recorded *Before* Robot Moves — Input `X` to Execution-Risk Model)
> Directly matches the 4 risk features in `finalll.pdf` (p. 5 & Fig. 1):

| Feature Column | Definition / Units | How to Compute / Collect | Why Taking This Data |
|---|---|---|---|
| `plan_length_m` | Total Euclidean length along global path (`m`) | Sum of `hypot(dx, dy)` across planned poses from `nav2_msgs/Path` | Tests whether longer paths increase cumulative slip/localization drift and execution failure. |
| `min_clearance_m` | Minimum distance from path waypoints to nearest wall/obstacle (`m`) | Distance transform / inflation lookup on global costmap along the candidate plan (`0.05 m` cells + scan) | Core safety feature: tight clearance (`< 0.20–0.25 m` on a `27 cm` chassis) strongly predicts stalls and recovery loops. |
| `mean_clearance_m` | Mean obstacle clearance along path (`m`) | Average clearance across path samples | Distinguishes one brief pinch point from a whole narrow corridor. |
| `high_cost_length_m` | Length of path inside high-cost costmap band (`m`, e.g. cost `>= 128` / inscribed-inflation zone) | Accumulate segment lengths where costmap value exceeds threshold | Quantifies how much of the route hugs walls/corners where MPPI struggles. |
| `heading_change_rad` | Cumulative absolute heading change along waypoints (`rad` or `deg`) | Sum `|wrap(theta_{i+1} - theta_i)|` over path segments | Differential-drive robots lose odometry accuracy and stall most often during sharp in-place turns. |
| `sharp_turn_count` | Number of corners `> 45°` | Count segment-angle jumps `> 0.785 rad` | Separates smooth curved paths (`Theta*`, `Hybrid A*`) from jagged grid paths (`A*`, `Dijkstra`) or erratic sampling (`RRT`). |
| `planning_time_ms` | Global planner compute latency (`ms`) | Planner node/action timestamp or `/lab` `Score all planners` benchmark (`5+` plans) | Measures onboard Raspberry Pi 5 compute overhead of each planner. |

#### B. Execution & Ground-Truth Outcome Metrics (Recorded *During & After* Each Trial — Target `Y`)
> Matches `finalll.pdf` (pp. 4–5) & Fig. 1 (`run logs, tape-measured error, failure causes`):

| Outcome Column | Units / Values | How to Collect | Why Taking This Data |
|---|---|---|---|
| `trial_id`, `route_id`, `planner`, `order_idx` | strings / int | Auto-generated in randomized block (`Route × Planner × Repeat`) | Prevents ordering bias (battery drop or motor heating hurting whichever planner runs last). |
| `battery_v_start`, `battery_v_end` | `V` | Entered from multimeter / INA219 | Confirms battery voltage stayed in valid operating band (`>= 7.8 V` on 2S). |
| `success` | `1` (reached goal cleanly) / `0` (failed/aborted/timeout/collision) | Goal status (`SUCCEEDED` within tolerance + no wall hit/manual E-stop) | Required to compute **Completion Rate** + **Wilson 95% CIs**. |
| `failure_cause` | `none` / `motor_stall` / `stuck_loop` / `collision` / `amcl_lost` / `no_path` / `timeout` | Auto-classified from logs + operator confirmation in UI card after run | Lets your paper explain *why* valid plans failed (Proposal Sec. 2: *"explains why valid global plans fail during execution"*). |
| `exec_time_s` | Seconds from `GO` to goal arrival or abort (`s`) | Logged by server controller timer | Primary efficiency metric across planners. |
| `driven_distance_m` | Actual path length traveled (`m`) | Integrated from AMCL/filtered pose along `10 Hz` trace | Computes **Path Execution Overhead** = `driven_distance_m / plan_length_m`. |
| `stuck_time_s`, `spin_time_s` | Seconds with negligible linear progress / excessive in-place spin (`s`) | Computed from `10 Hz` pose/velocity log | Captures slow oscillation/hesitation even on runs that eventually succeed. |
| `recovery_count` | Integer count of Nav2 recovery behaviors (backup / spin / clear costmap) | Count `/behavior_server` or controller recovery events | Directly tests Aim/Outcome: *"fewer recoveries than the best fixed planner"*. |
| `actual_min_clearance_m` | Closest real LiDAR obstacle gap observed during motion (`m`) | Min valid range from `/scan` minus robot footprint boundary at `10 Hz` | Verifies whether the robot stayed safer in reality, not just on the static costmap. |
| `amcl_final_error_m`, `amcl_final_yaw_err_deg` | Reported Euclidean & heading offset from target goal (`m`, `deg`) | Difference between `/amcl_pose` at finish and goal pose | Software-reported goal accuracy. |
| **`tape_measured_error_cm`** | Physical distance from robot chassis center/reference mark to taped `GOAL` X (`cm`) | **Measure on floor with tape measure** at the end of every trial | Essential ground truth! AMCL can report `5 cm` error while actual robot stopped `35 cm` off if localization drifted. |
| **`tape_measured_yaw_deg`** | Physical heading error vs taped `GOAL` line (`deg`, optional protractor/grid) | Measure alignment at `GOAL` tape | Useful for goal orientation accuracy (`Rotation Shim + MPPI`). |

---

### Stage 2 — AMCL Localization Failure, EKF Fusion & Recovery Dataset (`Aim ii` & `Aim iii`)

You need **3 controlled failure scenarios** tested **both WITHOUT your EKF+Recovery module (Baseline AMCL)** and **WITH your EKF+Recovery module**, over repeated trials on fixed trajectories:

| Scenario (`finalll.pdf` Aim ii) | How to Create It Physically in Your Room | Ground-Truth Collection Method |
|---|---|---|
| **1. Symmetric Environment** | Create a symmetric cardboard corridor or symmetric pairs of boxes along the route so two places look nearly identical to `RPLIDAR A1`. | Place **5–8 numbered floor-tape checkpoints** (`T1..Tk`) along the known route (`(x_gt, y_gt)` pre-measured in `room_map`), record timestamp/pause (`1 s`) or cross-marker when robot passes each tape mark. |
| **2. Dynamic LiDAR Occlusion** | While robot drives a known taped route, hold a cardboard shield or stand in front of/around the LiDAR at `~0.3–0.5 m` blocking `> 60–75%` of rays for fixed durations (e.g., `3 s`, `5 s`, `8 s`), then remove it. | Record exact occlusion start/end time (`t_fault_start`, `t_fault_end`) via UI button + floor-tape checkpoints along the path. |
| **3. Kidnapped Robot Problem (KRP)** | Pause/lift the robot mid-run and move it cleanly to a known taped displaced pose (e.g., `+0.80 m` lateral or `90°/180°` yaw rotation), set down, record event timestamp (`t_fault`). | Exact known pre-lift and post-drop `(x_gt, y_gt, theta_gt)` tape marks give exact ground truth for recovery error & time. |

#### Exact Localization Metrics to Record (`finalll.pdf` p. 5)

| Metric | Definition & Units | How to Compute | Why Taking This Data |
|---|---|---|---|
| **ATE (Absolute Trajectory Error)** | `RMSE` (and mean/max) of Euclidean distance `sqrt((x_est - x_gt)^2 + (y_est - y_gt)^2)` across synchronized timestamps/checkpoints (`m` or `cm`) | Compare `/amcl_pose` and `/odometry/filtered` (EKF) against taped ground-truth checkpoints (`T1..Tk`) or known clean reference run | Measures global localization accuracy before, during, and after localization failures. |
| **RPE (Relative Pose Error)** | Drift error `(dx, dy, d_theta)` over fixed distance/time intervals (`m / m` or `deg / m`) | Compare step-to-step displacement `Delta pose_est` vs true taped step `Delta pose_gt` (especially during occlusion when AMCL is blind and EKF takes over!) | Specifically evaluates how well your **Encoder + MPU6050 EKF** holds dead-reckoning accuracy during temporary LiDAR/AMCL outages. |
| **Laser Scan-Match Ratio & Covariance** | `%` scan rays matching map (`laser_fit`), AMCL covariance `trace(P_xy)` & `P_yaw` | Logged at `5–10 Hz` from `/amcl_pose` covariance + live scan-to-map checker | Features used by your **rule-based failure detector** to spot unreliable AMCL estimates. |
| **Failure Detection Time (`t_detect`)** | `t_detector_triggered - t_fault_injected` (`s`) + **False Positive Rate** on clean runs | Log timestamp of fault trigger button vs detector state transition | Quantifies how fast your rule-based detector catches AMCL failure without crying wolf during normal driving. |
| **Recovery Time (`t_recover`)** | `t_amcl_reconverged_within_threshold - t_detect` (`s`) & **Recovery Success Rate** (`%`) | Time until `laser_fit >= 85–90%` and pose error `< 0.15 m, < 10°` | Proves your automatic AMCL reinitialization works faster and more reliably than baseline AMCL. |

---

### Stage 3 — Integrated Framework Evaluation on Unseen Routes (`Aim iv`)

Once your **Execution-Risk Model + Selector** is trained from Stage 1 data and **EKF + Recovery** is integrated from Stage 2:

| Experiment Block | Test Conditions (`finalll.pdf` p. 5) | Planners Compared (Paired on Identical Routes) | Data Logged |
|---|---|---|---|
| **Block A: Unseen Static Constrained Routes** | `2–3` **brand-new routes** NOT used to train the Selector weights (e.g., narrow gaps, turns, longer path vs narrow shortcut tradeoffs) | **Proposed Selector** vs **Best Fixed Planner(s)** from Stage 1 (e.g., `A*`, `Theta*`, `Hybrid A*`) | Same `trials` schema: completion, time, recoveries, min clearance, `tape_measured_error_cm`, chosen planner & predicted risk scores. |
| **Block B: Dynamic / Moving Obstacle Runs** | Introduce an unmapped static box and a **moving obstacle** (cardboard/person crossing corridor at fixed cue) | **Proposed Selector** vs **Best Fixed Planner** | Same metrics + replanning count + minimum dynamic LiDAR clearance (`m`) + collision/near-miss notes. |
| **Block C: Combined Unseen + Fault Injection** | Unseen constrained route + `3–5 s` LiDAR occlusion or KRP mid-run | **Full Proposed System (Selector + EKF + Auto-Recovery)** vs **Fixed Planner + Baseline AMCL** | Both navigation metrics (`success`, `time`, `recoveries`, `tape_error`) AND localization metrics (`ATE`, `RPE`, `t_detect`, `t_recover`). |

---

## 4. Practical Physical Setup & Tape-Measurement Protocol (In Your Room)

Because this is a **low-cost real-robot benchmark without an overhead Vicon/OptiTrack motion-capture system**, clean floor-tape fiducials make your paper data defensible to reviewers:

1. **Fixed Floor Coordinate Tape:**
   - Lay down high-contrast masking tape at `START` (`T` mark showing exact **chassis center/rear axle** AND forward `+X` heading line) and at each `GOAL` (`G1, G2, ...`).
   - Put a tiny permanent pointer mark (e.g., white dot/arrow) on the underside/front bumper and center of the `base_link` axle of the robot chassis so every measurement uses the exact same physical point on the robot.
2. **How to Measure `tape_measured_error_cm` in 10 Seconds:**
   - When the robot stops, mark the floor point directly under the robot's reference mark (or hold a small plumb/ruler edge vertically down from the reference mark).
   - Measure straight-line distance to the `GOAL` cross center in `cm` (plus optional heading offset with a phone angle app or floor protractor line).
3. **How to Measure `ATE / RPE` Without Motion Capture:**
   - Stick **intermediate tape stations (`T1..T6`)** `0.5 m` or `1.0 m` apart along the known corridor/test path, and record their exact `(x, y)` relative to `START` using a tape measure (and cross-check against `room_map`).
   - Optionally mount a phone overhead or record side-video showing the tape grid if you want frame-by-frame trajectory verification for a subset of runs.
4. **Trial Ordering & Battery Control (Crucial!):**
   - Never run 10 `A*` runs first and 10 `RRT*` runs last! Run in **randomized or cyclic interleaved order** (e.g., `A* -> Dijkstra -> Theta* -> Hybrid A* -> RRT -> RRT*` per round) so battery voltage decay affects all planners equally.
   - Recharge or swap packs whenever voltage drops below **`7.8 V` (2S)** or the pack's low-voltage knee, and record `Battery V` on every round.

---

## 5. Statistical Sample Size & Analysis Plan (Per `finalll.pdf` p. 5)

Your proposal commits to **Wilson confidence intervals** and **paired statistical tests**:

- **Recommended Minimum Trial Counts (Practical & Publishable):**
  - **Stage 1 (6 planners × 3 routes × 5–10 repeats):** `90–180` total trials (`>= 5` repeats per planner per route minimum; `10` repeats gives noticeably tighter Wilson CIs!).
  - **Stage 2 (3 fault scenarios × 2 modes [Baseline AMCL vs EKF+Recovery] × 5–10 repeats):** `30–60` localization trials.
  - **Stage 3 (Unseen evaluation: Proposed vs Top 1–2 Fixed Planners × 2–3 routes/conditions × 10 repeats):** `60–90` trials.
- **Statistical Tests to Apply to the Collected CSVs:**
  - **Completion Rate (`success`):** Report proportion + **95% Wilson score confidence interval**; compare Selector vs each fixed planner on paired routes using **McNemar's exact test**.
  - **Continuous Metrics (`exec_time_s`, `min_clearance_m`, `tape_measured_error_cm`, `recovery_count`, `ATE`, `RPE`, `t_recover`):** Check normality; use **Wilcoxon signed-rank test** (non-parametric paired test, ideal for `N = 10–30` non-normal robot trials) or paired *t*-test when normal, and report median + IQR alongside mean ± SD.

---

## 6. Critical Pre-Collection Bug & Integrity Checks (Learned from `run.pdf`)

Before collecting a single official paper trial, verify these known pitfalls when `shourv-pi` is online:

1. **RRT / RRT* Caching / Identical-Path Bug (`run.pdf` p. 85):** Earlier static tests saw `RRT` and `RRT*` return identical paths on `R1-trophy`. Inspect the OMPL/Nav2 planner plugin configuration in `nav2_params_multi.yaml` before running Stage 1 so `RRT` and `RRT*` truly produce distinct sampling-based paths.
2. **40-Second ESP32 Boot Rule:** Every time `esp32_ros_bridge` opens the serial port, **do not touch the robot for `40–45 s`** so MPU6050 gyro bias calibrates cleanly.
3. **LiDAR `180°` Orientation:** Keep `--yaw 3.14159265` on `base_link -> laser` static TF verified before any run (confirm front wall points appear in front in the UI).
4. **PWM Cap & Battery Match:** Confirm `/motor_tuning` (`PWM_LIMIT` up to `255`, `battery_volts` matched to your actual `3.7 V` 4-cell / `8.4 V` / `14.0 V` pack) yields smooth motion without left-wheel stalling before logging planner trials.
5. **Save vs Discard Discipline (`run.pdf` p. 88):** Only save genuine valid runs to official dataset CSVs (keep aborted hardware/cable-snag sanity runs marked or discarded in a separate `debug_trials.csv`).

---

## 7. Next Engineering Steps (Once Raspberry Pi Reconnects)

1. Verify `~/maps/room_map.pgm` and `~/maps/room_map.yaml` and inspect existing `~/robot_web/lab_server.py` / `nav2_params_multi.yaml` / `trials.csv` schema on `shourv-pi`.
2. Fix any planner-plugin issue (`RRT`/`RRT*` uniqueness) and verify all **4 path-risk features** (`min_clearance_m`, `high_cost_length_m`, `heading_change_rad`, `plan_length_m`) are logged accurately per candidate plan in `/lab`.
3. Build & test the **Stage 2 EKF node (`robot_localization` or custom Python EKF fusing `/encoder` + `/imu`) + AMCL failure detector + auto-recovery** with synchronized `rosbag2` + checkpoint CSV logging for **ATE, RPE, `t_detect`, and `t_recover`**.
4. Collect Stage 1 training trials -> fit interpretable risk weights offline -> deploy **Stage 3 trained Selector** -> run Stage 3 unseen + dynamic obstacle trials and generate Wilson CIs + paired test tables.
