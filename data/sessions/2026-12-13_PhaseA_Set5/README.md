# Phase A, Set 5 (static unmapped box): 2026-12-13

Set 5 of 6 of the Phase A training data (runs 121-150 of 180). Copied from the Pi on 2026-12-13. Same procedure as Sets 1-4 (see ../2026-12-09_PhaseA_Set1/README.md).

## Layout (all 30 runs; C1, chosen 2026-12-12)
- R1 box: one box at (5.12, -0.02), on the R1 path (where the Set 1-2 gap was).
- R2 box: one box at (3.90, 0.10), on the median R2 driven path of Sets 3-4 (~0.6 m free on both sides). From G3: 1.10 m toward G1, then 0.72 m to the right.
- Both boxes stay in place for every run (R1 and R2). B1 and the boards removed; room furniture as mapped.
- R1: G2 -> G1, R2: G3 -> G1, robot front facing G1. Map `room_mj_s308` (edited 2026-12-09). Boxes are not in the map.

## Result
30/30 runs saved, **30 success, 0 fail**, no manual help. Time 12-55 s, recoveries 0-5.
7 discarded attempts: S5-R01 x2 (R2 A*), S5-R06 x3 (R1 Hybrid A*), S5-R19 x1 (R1 RRT*), S5-R27 x1 (R1 RRT). Reasons not recorded.

| Route | Planner | success / n |
|---|---|---|
| R1 | A* | 3/3 |
| R1 | Dijkstra | 3/3 |
| R1 | Hybrid A* | 2/2 |
| R1 | RRT | 2/2 |
| R1 | RRT* | 4/4 |
| R1 | Theta* | 1/1 |
| R2 | A* | 5/5 |
| R2 | Dijkstra | 2/2 |
| R2 | Hybrid A* | 3/3 |
| R2 | RRT | 1/1 |
| R2 | RRT* | 2/2 |
| R2 | Theta* | 2/2 |
(Set 6 completes 5 per route x planner for the static-box condition.)

Path field (filled from the notes on 2026-12-13): "predefined path" for 28 runs; **"did not follow predefined path" for S5-R18 (R1 RRT*) and S5-R27 (R1 RRT)**.
Battery before 10.61-11.69 V (same ~11-12 V pack as Sets 2-4), lowest after 10.57 V.
Start pose spread: R1 x 4.79-4.81, y -1.00 to -0.90, yaw 82-88 deg; R2 x 2.68-2.74, y 0.80-0.85, yaw -4 to 2 deg.
All runs: complete files, planner confirmed. Session still `sess_20261206_075050`.

## Meaning of the path field (Sets 3-6)
"predefined path" = the robot drove along the planned path that the dashboard showed when START was pressed (the path of the run's planner). "did not follow predefined path" = the robot left that planned path during the run (e.g. replanned and took a different way). Judged by the operator watching the dashboard; the planned path (paths/<id>.json, chosen candidate) and the driven path (driven_path) are both logged, so it can be checked objectively.

## Files
| Path | What |
|---|---|
| trials_PhaseA_Set5_all.csv | the 30 saved Set 5 rows (87 columns) |
| raw/{trials,timeseries,paths}/ | per-trial data for the 30 saved runs |
| raw/costmaps/ | costmaps for all 37 attempts (incl. 7 discarded) |
| logs/ | run log, 6-set plan + setup, discards, events, candidates, sessions, checks |
| map/ | edited map + original |
| snapshot/paper_data_2026-12-13_set5_pi.tar.gz | full copy of ~/paper_data on the Pi (same file as Pi archive PhaseA_Set5_complete_20261212_162901.tar.gz) |
