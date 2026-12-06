# 1-Page Operator Checklist (`http://shourv-pi.local:8080/lab`)

> **Pre-registered Success Rule (DO NOT CHANGE AFTER DATA COLLECTION):**
> `result = success` **iff** Nav2 `Reached goal` **AND** tape-measured error $\le 12\text{ cm}$ **AND** `manual_help = no`.

---

## A. Once Per Session (Before First Trial)
- [ ] **Power & Arena**: Inspect wheels, RPLidar, floor, lighting; measure & photograph obstacle layout (`photos/`).
- [ ] **Start Session**: Fill `Operator`, `Room/Arena`, `Floor`, `Lighting`, `Battery Pack`, `Full Charge V`, upload arena photo -> click **Start Session** (writes `sessions.csv` + checksums).
- [ ] **Voltage & Freeze Tune**: Measure pack voltage with multimeter; enter in `Motor Speed (PWM)` -> click **Apply PWM**, then click **Freeze Tune** (`Param hash` locks).
- [ ] **Check 1 — Gyro Drift (30 s)**: Robot still on floor -> click **Run 30s** (`< 1.0 deg` required -> **PASS**).
- [ ] **Check 2 — Odometry (1.00 m)**: Align to 1.00 m tape line -> **Start**, drive straight 1.00 m by tape -> **Finish** (`<= 8 cm` error -> **PASS**).
- [ ] **Check 3 — 360° Spin**: **Start**, turn robot one full 360° circle -> **Finish** -> verify gyro/AMCL vs 360° (**PASS**).
- [ ] **Check 4 — Localization**: Place robot on **taped START mark**, click **Auto-localize**, then click **Verify Fit** (`fit >= 80%` -> **PASS**).

---

## B. Before Each Trial (Pre-Trial Gate)
- [ ] **Queue Order**: Click **Load Next** in `Random Queue` (never reorder or run one planner consecutively).
- [ ] **Battery Threshold**: Measure battery voltage with meter (**DO NOT run below cutoff voltage — swap/recharge pack**); type `Batt V (pre)` matching frozen tune (within `1.2 V`).
- [ ] **Start Mark**: Place robot squarely on the taped START pose mark -> click **Auto-localize** -> verify `fit >= 80%` -> set `On tape mark? = yes`.
- [ ] **Condition Metadata**: Verify `Obstacle condition`, `Layout ID`, and `Gap (cm)` match physical setup.

---

## C–F. During & Immediately After Each Trial
- [ ] Click **GO** (`Lab` records pre-trial snapshot, all 6 candidate features + `plan_costmap.npz`, and starts 10 Hz logger).
- [ ] **Moving Obstacle runs**: As person begins pushing obstacle across path, click **Moving Obs Push** to timestamp the cue in `events.csv`.
- [ ] **Emergency / Help**: Click **STOP** or **Manual Help** if touching robot (`Manual Help` marks run `fail`).
- [ ] Wait for `"Run ended (...): measure tape error, post battery V & save"`.
- [ ] Measure **absolute position error (cm)** with tape (`<= 12 cm` threshold), optional heading error (`deg`), and **Battery V after run**.
- [ ] If failed, select true **Failure Cause** (`planner_path`, `controller`, `localization`, `motor_battery`, `unmapped_obstacle`, `moving_obstacle`, `operator`, `other`).
- [ ] Click **Save** (or **Discard** with mandatory reason logged to `discarded.csv`). Never delete saved rows; use **VOID** with `void_reason` only for invalid glitches.

---

## G. End of Session
- [ ] Click **Download Folder (.zip)** (includes all CSV/JSON/NPZ + `SHA256SUMS.txt` + `session_audit.json`).
- [ ] On laptop, verify reproducibility & generate tables/plots:
  - `python3 scripts/recompute_candidates.py <paper_data_dir>`
  - `python3 scripts/analyze_paper.py <paper_data_dir>`
