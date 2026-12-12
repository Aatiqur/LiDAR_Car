# LiDAR_Car — Execution-Risk-Aware Adaptive Navigation on a Low-Cost Differential-Drive Robot

> **Research Paper / Thesis Project:**  
> *Execution-Risk-Aware Adaptive Global Planner Selection for Reliable Navigation of a Low-Cost Differential-Drive Robot in Constrained Indoor Environments*  
> **Authors:** Mr. Sanjoy Das (ID: 2102065), Mr. Shourv Tarafder (ID: 2102090) — Under the supervision of **Dr. Muhammad Ahsan Ullah**, Professor, Department of Electrical and Electronic Engineering, Chittagong University of Engineering & Technology (CUET), Chattogram-4349, Bangladesh (see [`finalll.pdf`](./finalll.pdf)).

---

## 0. Current Status and Resume Point (updated 2026-12-13 03:35)

> Note: route definitions in sections 4-5 below are from the older `room_map_s308` plan. The current data uses map `room_mj_s308` (7 phantom cells near G2 removed on 2026-12-09; original kept as `room_mj_s308_orig_20261209`) with R1 = G2 (4.86, -0.90) -> G1 (5.39, 0.86) and R2 = G3 (2.80, 0.82) -> G1.

### Phase A progress: 150 / 180 runs

| Set | Condition | Runs | Result | Data folder |
|---|---|---|---|---|
| 1 | gap 40 cm | 30/30 | 29 success, 1 fail | [`2026-12-09_PhaseA_Set1`](./data/sessions/2026-12-09_PhaseA_Set1/README.md) |
| 2 | gap 40 cm | 30/30 | 29 success, 1 fail | [`2026-12-11_PhaseA_Set2`](./data/sessions/2026-12-11_PhaseA_Set2/README.md) |
| 3 | none (no obstacle) | 30/30 | 30 success | [`2026-12-12_PhaseA_Set3`](./data/sessions/2026-12-12_PhaseA_Set3/README.md) |
| 4 | none (no obstacle) | 30/30 | 30 success | [`2026-12-12_PhaseA_Set4`](./data/sessions/2026-12-12_PhaseA_Set4/README.md) |
| 5 | static unmapped box | 30/30 | 30 success | [`2026-12-13_PhaseA_Set5`](./data/sessions/2026-12-13_PhaseA_Set5/README.md) |
| 6 | static unmapped box | 0/30 | - | next (same boxes as Set 5) |

- Gap condition complete (Sets 1+2) and no-obstacle condition complete (Sets 3+4): 5 runs per route x planner each.
- Other data: pilot R1 A* 15/15 ([`2026-12-06_pilot_R1_Astar`](./data/sessions/2026-12-06_pilot_R1_Astar/README.md), pilot only, not for IPS); first Phase A try ([`2026-12-06_PhaseA_part1`](./data/sessions/2026-12-06_PhaseA_part1/README.md), renamed `PhaseA_try1`, not used); first Set 2 try (13 runs, batch `PhaseA_S2_try1_20261211` on the Pi, not used).
- Zips for sharing: `data/exports/PhaseA_Set1_2026-12-09.zip`, `data/exports/PhaseA_Set2_2026-12-11.zip`.
- Pi archives: `~/paper_data/archives/PhaseA_Set2_complete_*.tar.gz`, `PhaseA_Set3_complete_*.tar.gz`, `PhaseA_Set4_complete_*.tar.gz`, `PhaseA_Set5_complete_*.tar.gz`.

### How data is collected now
Phase A set dashboard on `/lab` (right column, "Phase A run"): pick Set (1-6) and Run (1-30) -> setup note (start, end, gaps, robot front "facing G1") -> battery V -> START. START localizes (whole map), checks pose (<= 0.25 m, <= 20 deg) and start-cell cost (< 99), drives with the run's fixed planner and confirms it on `planner_selector`. Plan = fixed copy of the seed-42 queue (`~/paper_data/phasea_plan.json`); run log `~/paper_data/phasea_runs.json`. Saved runs can be deleted (kept as VOID) from the right sidebar.

Pi address changes with the Wi-Fi network: use `http://shourv-pi.local:8080/lab` or check `hostname -I` (last: 10.161.138.182). Launch: `ROBOT_MAP=/home/shourv/maps/room_mj_s308.yaml nohup bash ~/robot_web/start_all.sh 4.84 -0.94 1.5708 > /tmp/start_all.log 2>&1 &`

### Open issues (for the paper)
1. **Discarded attempts** ("operator_abort"): Set 1: 10, Set 2: 12, Set 3: 2. Reasons not recorded; mostly Hybrid A* and RRT*. If they were robot problems they should count as failures.
2. **Battery pack changed between sets**: S1-R01/R02/R04 ~14.6 V; rest of Set 1 2S LiPo 6.8-8.3 V; Sets 2-3 ~10.4-12.3 V. PWM rescaled per run; use battery voltage as a covariate, keep one pack from now on. Low battery caused Pi power loss/reboots on 2026-12-09/10.
3. **Through/around** filled in afterwards for 14 Set 1 runs; S2-R07, S2-R08 blank; Sets 3-5 path field: "predefined path" = robot followed the planned path shown on the dashboard at START; "did not follow predefined path" = it left that path (S3-R01, S5-R18, S5-R27). S4-R22..R25 battery values corrected 11.2x -> 11.3x.
4. All runs so far are under session `sess_20261206_075050`; start a new session + 4 checks.
5. C1 (static unmapped box) layout for Sets 5-6, set 2026-12-12: R1 box at (5.12, -0.02); R2 box at (3.90, 0.10) (on the median R2 driven path from Sets 3-4, ~0.6 m free on both sides). Both boxes stay in place for all 60 runs.

### Next
1. Set 6 (static unmapped box, same layout as Set 5: R1 box (5.12,-0.02), R2 box (3.90,0.10)). New session + checks first; same battery pack; save every run.
3. Back up after every set (Pi archive + Mac session folder).
4. After Phase A: fit the selector on Phase A data, freeze it, then Phase B on test routes (R3-R5, up to R8).

---

## 1. Project & Paper Overview

Low-cost differential-drive mobile robots can compute collision-free global paths in milliseconds in ROS 2 Nav2, yet frequently stall, oscillate, trigger excessive recovery behaviors, or lose localization when executing those plans in narrow indoor spaces. Rather than evaluating algorithms only in simulation, this project builds a real-robot testbed and an **interpretable online execution-risk-aware planner selection & localization-recovery framework**.

### Specific Research Aims (`docs/finalll.pdf`)

1. **Aim (i) — Real-Robot Multi-Planner Benchmark:** Measure `A*` (`GridBased`), `Dijkstra`, `Theta*`, `Hybrid A*` (`SmacPlannerHybrid`), `RRT`, and `RRT*` under identical Nav2 conditions on a constrained low-cost differential-drive robot (`room_map_s308`, `~45 cm` gaps for a `27 × 27 cm` chassis).
2. **Aim (ii) — AMCL Failure Investigation & Detection:** Characterize and detect AMCL localization failures under three physical fault scenarios: **symmetric indoor corridors**, **dynamic LiDAR occlusion**, and the **Kidnapped Robot Problem (KRP)**.
3. **Aim (iii) — Encoder + IMU EKF Fusion & Recovery:** Fuse wheel encoder odometry (`374 CPR`) and `MPU6050` IMU measurements via Extended Kalman Filter (EKF) to maintain pose continuity during LiDAR/AMCL outages and support automatic AMCL recovery.
4. **Aim (iv) — Execution-Aware Adaptive Planner Selector:** Predict execution risk directly from candidate path geometry (`clearance`, `high-cost length`, `heading changes`, `total length`) and select the safest feasible planner online, aiming for higher task completion and fewer recovery events than any single fixed planner on unseen routes and dynamic obstacles.

---

## 2. Hardware & Software Architecture

### Hardware Stack (`shourv-pi`)

| Component | Details / Config |
|---|---|
| **Onboard Compute** | Raspberry Pi 5 (`aarch64`, Ubuntu, **ROS 2 Jazzy + Nav2**), host `shourv-pi` (`10.247.160.182` / `shourv-pi.local`) |
| **Motor & Sensor MCU** | ESP32 via CH340 USB-UART (`/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0`, `115200` baud), L298N H-bridge (`IN1=16, IN2=17, ENA=27, IN3=18, IN4=19, ENB=14`) |
| **2D LiDAR** | RPLIDAR A1 via CP2102 USB-UART (`/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0`, `115200` baud, `~7 Hz`, mounted **180° reversed** `yaw = π`, `x = +0.10 m`) |
| **Encoders & IMU** | Dual `374 CPR` wheel encoders (`ODOM_SCALE = 1.0997`, wheel dia `65–70 mm`, `wheel_base = 0.232 m`, `LEFT_TICK_SIGN = -1`, `RIGHT_TICK_SIGN = +1`) + `MPU6050` I2C IMU (`0x68`) streamed at `~19.5–19.7 Hz` |
| **Chassis** | `27 × 27 cm` (`[-0.04..0.235] × [-0.135..0.135]` m footprint), `8.4 V` 2S or `14.0 V` battery pack |

### Key Software & Navigation Config

- **Global Planners (`planner_server` in [`nav2_params_multi.yaml`](./raspi_backup/ros2_ws/config/nav2_params_multi.yaml)):**
  - `GridBased` (`NavfnPlanner`, `A*`, `tolerance: 0.25`)
  - `Dijkstra` (`NavfnPlanner`, `use_astar: false`, `tolerance: 0.25`)
  - `ThetaStar` (`ThetaStarPlanner`, any-angle)
  - `HybridAStar` (`SmacPlannerHybrid`, Dubin kinematics)
  - `RRT` & `RRTStar` (custom C++ [`rrt_planner`](./raspi_backup/ros2_ws/src/rrt_planner/src/rrt_planner.cpp) with `reuse_path: false`)
- **Controller & Safety:** `RotationShimController` + `MPPIController` (`CostCritic`, `PathAlignCritic`, `PathFollowCritic`), `CollisionMonitor`, `bt_gap_replan.xml`.
- **Web Lab & Logger (`http://10.247.160.182:8080/lab`):** [`lab_server.py`](./raspi_backup/robot_web/lab_server.py) + [`paper_lab.html`](./raspi_backup/robot_web/paper_lab.html) extending [`robot_map_server.py`](./raspi_backup/robot_web/robot_map_server.py).

---

## 3. Repository Structure

```text
LiDAR_Car/
├── README.md                     # Project & paper guide, status, roadmap
├── docs/
│   ├── PAPER_DATA_COLLECTION_GUIDE.md   # Data dictionary, tape protocol, statistics plan
│   ├── PAPER_OPERATOR_CHECKLIST.md      # Session start, per trial, session end
│   ├── ROBOT_RUNBOOK_AND_PLAN.md        # Hardware, serial, battery scaling, bring-up
│   ├── finalll.pdf                      # Research proposal (CUET EEE)
│   └── run.pdf                          # Hardware & ROS 2 debugging log
├── figures/
│   ├── room_map_s308_2d.png, room_map_s308_markers.png
│   └── routes/                          # R1-R8 route previews (START green, VIA orange, GOAL red)
├── data/
│   ├── sessions/                        # NEW paper data, one folder per session
│   └── archive/                         # Old/demo data, not used in the paper
├── scripts/                             # deploy_to_pi.sh, analyze_paper.py, recompute_candidates.py
└── raspi_backup/                        # Mirror of the Pi (deploy_to_pi.sh copies from here)
    ├── maps/                            # Active arena: room_map_s308.pgm/.yaml
    ├── robot_flash/FinalCode_ROS_SAFE_SERIAL/  # ESP32 firmware
    ├── robot_web/                       # lab_server.py, paper_lab.html, start_all.sh, SLAM web (_backups/ = old versions)
    ├── ros2_ws/config/                  # Nav2 params, BT XML, SLAM config
    ├── ros2_ws/src/                     # esp32_ros_bridge, rrt_planner, odom_tf_broadcaster, ...
    └── paper_data/                      # Pi data-folder settings: routes.json, imu_offsets.json, README
```

---

## 4. What Has Been Completed So Far (Done)

### Hardware, Bridge & Mapping
- Verified ESP32 USB-UART motor & sensor packet streaming (`ROS,...` CSV at `~19.7 Hz`, `MOTOR,L,R` closed-loop wheel PI + start-kick control) and corrected `180°` reversed RPLIDAR TF (`yaw = π`).
- Built live **Motor Speed (PWM)** sliders & battery presets (`14V`, `120`, `180`, `Max 255`) pushing live updates via `/motor_tuning` to `bridge_node.py`.
- Implemented **15-second Stationary IMU Calibration** (`Calibrate IMU (15s)` in `/lab` → `/lab/calibrate_imu` → `/imu/calibrate` inside [`bridge_node.py`](./raspi_backup/ros2_ws/src/esp32_ros_bridge/esp32_ros_bridge/bridge_node.py)): locks wheels stopped, aborts safely if moved, averages accel/gyro/yaw-drift biases, saves persistently to `~/paper_data/imu_offsets.json`, and compensates `/imu` + `/odom` continuously. *(Verified live on Pi: `294` samples over `15.01 s`, `gz_off = +0.001 deg/s`, `yaw_drift = +0.13 deg/min`.)*
- Mapped Room **S308** (`room_map_s308.pgm` + `room_map_s308.yaml`, `154 × 79` cells at `0.05 m/cell`) and set it as the default map in both `start_all.sh` and `robot_map_server.py`.

### Nav2 Narrow-Gap Tuning & Bug Fixes
- Tuned MPPI & local costmap in `nav2_params_multi.yaml` (`inflation_radius: 0.28`, `cost_scaling_factor: 10.0`, `CostCritic: 8.5`, `xy_goal_tolerance: 0.18`) — validated with **7/7 clean doorway passes** in [`gggg/gggg_trial.csv`](./gggg/gggg_trial.csv) (`23.9–37.1 s`, `0.2 s` max stall, `0–7.6 cm` tape error).
- Audited `gggg` against `finalll.pdf` and fixed two subtle planner-benchmarking bugs:
  - Set **`reuse_path: false`** on `RRT` and `RRTStar` (eliminating `0.18–0.22 ms` stale cached-path readings on runs 3–7).
  - Increased **`tolerance: 0.25`** on `GridBased` (`A*`) and `Dijkstra` (preventing spurious `A*` planning drops like run #6).

### Experiment Dashboard, Route Presets & Full Data Exporter (`/lab`)
- **8 Standardized Routes (`R1–R8`)** validated on `room_map_s308.pgm` (previews in [`figures/routes/`](./figures/routes)) with a **`Route Preset (R1–R8)`** dropdown and live **Start (green) / Via (orange) / Goal (red)** markers in `paper_lab.html`:
  - `R1` **Open**: `G2 (4.24, -0.49) -> G1 (4.75, 1.34)` (`2.06 m`, min clr `0.43 m`)
  - `R2` **45 cm Gap**: `S1 (-0.52, 0.33) -> G5 (2.24, 0.45)` (`2.84 m`, min clr `0.20 m`, `gap_cm=45`)
  - `R3` **Corner (`~90°`)**: `S3 (4.42, 0.43) -> G3 (2.11, 1.15)` (`2.59 m`, min clr `0.28 m`)
  - `R4` **U-turn (3-point `Start -> Via -> Goal`)**: `G1 (4.75, 1.34) -> G5 (2.24, 0.45) -> G2 (4.24, -0.49)` (`5.27 m`, min clr `0.28 m`), with multi-leg planning (`ComputePathToPose` `use_start=True`) and continuous `NavigateToPose` execution inside `lab_server.py`.
  - `R5` **Clutter**: `S1 (-0.52, 0.33) -> G1 (4.75, 1.34)` (`5.71 m`, `static_unmapped` + boxes)
  - `R6` **Along Wall**: `G4 (-0.90, -0.23) -> W1 (-0.95, 1.50)` (`1.77 m`, min clr `0.25 m`)
  - `R7` **Door**: `S2 (0.66, 0.77) -> G2 (4.24, -0.49)` (`4.12 m`, min clr `0.20 m`)
  - `R8` **Diagonal**: `G4 (-0.90, -0.23) -> G3 (2.11, 1.15)` (`3.78 m`, min clr `0.18 m`)
- **Automated Dataset Export (`Download Folder (.zip)`):**
  - `*_trial.csv`: **60 columns** including route/pose labels, active PWM settings, battery voltage, completion/time/distance/stalls/spins/recoveries, tape pos & yaw error, chosen-planner risk features, and Aim (ii)/(iii) localization fault timestamps & covariance metrics.
  - `*_candidates.csv`: Flattened 6-planner candidate path features per run (`length_m`, `clearance_m`, `highcost_m`, `highcost_frac`, `turn_rad`, `sharpest_rad`, `plan_ms`, `risk`) ready for risk-model training.
  - `*_trace.csv` + `runs/*.json`: Full `10 Hz` telemetry (`map_pose`, `cmd_v/w`, `v/w`, `near_laser_m`, `near_new_m`, `fit`, `cov_xy`, `cov_yaw_deg`, `/odom`, `/imu`, `/odometry/filtered`).
  - Live **Mark Fault Injected / Fault Cleared** controls and fault-scenario tagging (`symmetry`, `lidar_occlusion`, `kidnapped_robot`).

---

## 5. What To Do Next (In-Depth Roadmap)

### Experimental Run Schedule (`624` Planned Runs Total)

| Phase | Scenarios | Algorithms / Methods | Runs | Purpose |
|---|---|---|---|---|
| **Phase 0 — Pilot** | `R1, R2, R3, R5, R7` | All `6` planners (`1` run each) | **30** | Paper (end-to-end sanity & variance check) |
| **Phase 1 — Training** | `R1–R8` | `A*, Dijkstra, Theta*, Hybrid A*, RRT, RRT*` (`8` runs each) | **384** | Paper (planner benchmark + risk-model training data) |
| **Phase 2 — Held-Out Test** | `H1` (new boxes), `H2` (corner near door), `H3` (person crossing) | `Risk-model selector`, `Bandit selector`, `Best fixed planner`, `Largest-clearance rule`, `Nav2 default` (`12` runs each) | **180** | Paper (unseen & dynamic obstacle evaluation) |
| **Phase 3 — Localization** | `Symmetric area`, `LiDAR blocked`, `Kidnapped robot` | `AMCL + laser fit + EKF` (`10` each, paired Baseline vs EKF+Recovery) | **30** | Thesis only |

### Step-by-Step Execution Plan

#### Step 1 — Complete Phase 0 Pilot (`30 runs`)
1. Open `http://10.247.160.182:8080/lab`, click **Archive & New Batch** (to archive older `7` demo rows cleanly), verify **S308** map is displayed.
2. Click **`Calibrate IMU (15s)`** with the robot stationary; check **Battery voltage** (`>= 7.8 V` on 2S or `14.0 V` pack) and matching **PWM** preset.
3. For each route (`R1, R2, R3, R5, R7`), run all `6` planners in **cycled/interleaved order** (do not run all `A*` first and all `RRT*` last, to prevent battery sag bias):
   - Place chassis cleanly on green **START** mark, verify **Auto-localize** `>= 90%`, press **GO**, measure floor **Tape pos error (cm)** (and optional yaw error / failure cause), click **Save**.
4. Export `.zip` after Phase 0 and inspect `*_trial.csv`, `*_candidates.csv`, and `*_trace.csv` to verify zero missing columns, valid `plan_ms` variance on `RRT`/`RRT*`, and clean `10 Hz` traces.

#### Step 2 — Run Phase 1 Training Dataset (`384 runs`)
1. Tape permanent `START` (`T`-cross + `+X` line) and `GOAL` (`G1–G5`, `W1`) fiducials on the S308 floor so chassis placement is repeatable within `<= 2 cm`.
2. Execute `8` randomized cycles of `6 planners × 8 routes (R1–R8)`. Keep standardized `R5` box positions taped on the floor so every planner faces identical clutter geometry.
3. Export consolidated batches cleanly so `*_candidates.csv` contains all `384 × 6 = 2,304` candidate path evaluations paired with ground-truth execution outcomes.

#### Step 3 — Train Execution-Risk Model & Implement Missing Phase 2 Baselines (Engineering Work)
Before running Phase 2 (`180 runs`), add two lightweight components offline from Phase 1 data:
1. **Fit Risk-Model Weights (`selector_weights.json`):** Train logistic/regularized risk regression on `*_candidates.csv` + `*_trial.csv` mapping `(clearance, highcost_frac, turn_rad, length, plan_ms)` → `P(fail / stall / recovery)` and push updated weights to `~/paper_data/selector_weights.json`.
2. **Add Missing Phase 2 Selectors to `lab_server.py` & `paper_lab.html`:**
   - **`Largest-clearance rule`**: Pick `argmax(clearance)` among feasible planners.
   - **`Bandit selector`**: Implement contextual/online multi-armed bandit selector (`LinUCB` / Thompson sampling / EXP3) updating rewards from trial success, time, and recoveries.
   - Add **`H1`**, **`H2`**, **`H3`** route/scenario presets to `paper_lab.html`.

#### Step 4 — Verify & Launch EKF Fusion + Run Phase 3 Localization (`30 runs` + Recovery Check)
Before running Phase 3 (`symmetry`, `lidar_occlusion`, `kidnapped_robot`):
1. Confirm/configure **`robot_localization` (`ekf_node`)** (or Python EKF node) fusing `/odom` + `/imu` onto `/odometry/filtered` on `shourv-pi` (ensure `~/robot_web/lab_server.py` already captures `/odometry/filtered` in `*_trace.csv`!).
2. Implement and validate the **rule-based AMCL failure detector + auto-recovery node/hook** (monitoring `laser_fit < 0.60` and AMCL covariance thresholds `cov_xy`, `cov_yaw_deg` + fallback to EKF + global re-localization).
3. Place `5–8` measured floor checkpoints (`T1..Tk`) along fixed symmetric/occlusion/KRP test lines and record paired runs **without** and **with** EKF + Recovery, using **`Mark Fault Injected`** and **`Fault Cleared`** buttons for exact `t_detect` and `t_recover`.

#### Step 5 — Execute Phase 2 Held-Out Evaluation (`180 runs`) & Paper Statistical Analysis
1. Run `12` interleaved repeats across `H1` (unseen box clutter), `H2` (tight corner near doorway), and `H3` (person crossing path at timed cue) for all `5` methods (`Risk-model selector`, `Bandit selector`, `Best fixed planner`, `Largest-clearance rule`, `Nav2 default`).
2. Generate final paper figures and statistics directly from exported CSVs:
   - **Completion Rate:** proportions with **95% Wilson confidence intervals** + paired **McNemar's exact test**.
   - **Continuous Navigation Metrics (`seconds`, `min_laser_m`, `tape_err_cm`, `recoveries`, `stall_s`, `driven_m / plan_m`):** median (IQR) + mean (± SD) with **Wilcoxon signed-rank tests**.
   - **Localization Metrics:** **ATE** (RMSE vs floor checkpoints), **RPE** (drift during LiDAR outage), **False Positive Rate**, **Failure Detection Time (`t_detect`)**, **Recovery Time (`t_recover`)**, and **Recovery Success Rate**.
   - **Commit & Push** final code, anonymized run CSVs, and plots to GitHub (`LiDAR_Car`) for reproducibility.
