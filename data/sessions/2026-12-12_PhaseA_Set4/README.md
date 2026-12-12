# Phase A, Set 4 (no obstacle): 2026-12-12

Set 4 of 6 of the Phase A training data (runs 91-120 of 180). Copied from the Pi on 2026-12-12. Same layout and procedure as Set 3 (see ../2026-12-12_PhaseA_Set3/README.md).

## Layout (all 30 runs)
- Condition `none`: all added obstacles removed (both R1 boxes, box B1, the boards around B1). Room furniture left as mapped.
- R1: G2 -> G1, R2: G3 -> G1, robot front facing G1. Map `room_mj_s308` (edited 2026-12-09).

## Result
30/30 runs saved, **30 success, 0 fail**. 3 discarded attempts (S4-R01, R02, R03, one each).

| Route | Planner | success / n |
|---|---|---|
| R1 | A* | 2/2 |
| R1 | Dijkstra | 4/4 |
| R1 | Hybrid A* | 3/3 |
| R1 | RRT* | 3/3 |
| R1 | Theta* | 3/3 |
| R2 | A* | 2/2 |
| R2 | Dijkstra | 3/3 |
| R2 | Hybrid A* | 3/3 |
| R2 | RRT | 2/2 |
| R2 | RRT* | 2/2 |
| R2 | Theta* | 3/3 |
(R1 RRT has no runs in Set 4 by the seed-42 plan; Set 3 had 5. Sets 3+4 together give 5 per route x planner for the no-obstacle condition.)

Path field and notes: "predefined path" for all 30 runs (path field filled from the notes on 2026-12-12).
Battery before 11.18-12.09 V (same ~11-12 V pack as Sets 2-3), lowest after 11.15 V. **S4-R22 to R25: battery values entered as 11.2x were corrected to 11.3x on 2026-12-12** (operator typo; noted in each row). S4-R22 "before" 11.30 kept as entered (may have been ~11.40).
Start pose spread: R1 x 4.79-4.89, y -0.99 to -0.90, yaw 75-92 deg; R2 x 2.68-2.79, y 0.80-0.86, yaw -7 to 3 deg.
All runs: complete files, planner confirmed. Session still `sess_20261206_075050`.

## Meaning of the path field (Sets 3-6)
"predefined path" = the robot drove along the planned path that the dashboard showed when START was pressed (the path of the run's planner). "did not follow predefined path" = the robot left that planned path during the run (e.g. replanned and took a different way). Judged by the operator watching the dashboard; the planned path (paths/<id>.json, chosen candidate) and the driven path (driven_path) are both logged, so it can be checked objectively.

## Files
| Path | What |
|---|---|
| trials_PhaseA_Set4_all.csv | the 30 saved Set 4 rows (87 columns) |
| raw/{trials,timeseries,paths}/ | per-trial data for the 30 saved runs |
| raw/costmaps/ | costmaps for all 33 attempts (incl. 3 discarded) |
| logs/ | run log, 6-set plan + setup, discards, events, candidates, sessions, checks |
| map/ | edited map + original |
| snapshot/paper_data_2026-12-12_set4_pi.tar.gz | full copy of ~/paper_data on the Pi (same file as Pi archive PhaseA_Set4_complete_20261212_090610.tar.gz) |
