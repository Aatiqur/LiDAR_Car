# Phase A, Set 3 (no obstacle): 2026-12-11/12

Set 3 of 6 of the Phase A training data (runs 61-90 of 180). Copied from the Pi on 2026-12-12. Same procedure as Sets 1-2 (see ../2026-12-09_PhaseA_Set1/README.md).

## Layout (all 30 runs)
- Condition `none`: all added obstacles removed (both R1 boxes, box B1, the boards around B1). Room furniture (chair, tables) left as mapped.
- R1: G2 -> G1, R2: G3 -> G1, robot front facing G1. Map `room_mj_s308` (edited 2026-12-09).

## Result
30/30 runs saved, **30 success, 0 fail**. 2 discarded attempts (S3-R10, S3-R30).

| Route | Planner | success / n |
|---|---|---|
| R1 | A* | 3/3 |
| R1 | Dijkstra | 1/1 |
| R1 | Hybrid A* | 2/2 |
| R1 | RRT | 5/5 |
| R1 | RRT* | 2/2 |
| R1 | Theta* | 2/2 |
| R2 | A* | 3/3 |
| R2 | Dijkstra | 2/2 |
| R2 | Hybrid A* | 2/2 |
| R2 | RRT | 3/3 |
| R2 | RRT* | 3/3 |
| R2 | Theta* | 2/2 |
(Set 4 completes 5 per route x planner for the no-obstacle condition.)

Path field (set 2026-12-12): **"predefined path" for 29 runs; S3-R01 (R2 Dijkstra): "did not follow predefined path"** (wrong gap). Notes say the same. For S3-R01..R03 the field was first entered as "through" by mistake and corrected.

Start pose spread: R1 x 4.79-4.89, y -0.99 to -0.90, yaw 84-92 deg; R2 x 2.68-2.78, y 0.80-0.86, yaw -3 to 1 deg.
Battery before 10.39-11.59 V (same ~11-12 V pack as Set 2), lowest after 10.31 V.
All runs: complete files, planner confirmed. Session still `sess_20261206_075050`.

## Meaning of the path field (Sets 3-6)
"predefined path" = the robot drove along the planned path that the dashboard showed when START was pressed (the path of the run's planner). "did not follow predefined path" = the robot left that planned path during the run (e.g. replanned and took a different way). Judged by the operator watching the dashboard; the planned path (paths/<id>.json, chosen candidate) and the driven path (driven_path) are both logged, so it can be checked objectively.

## Files
| Path | What |
|---|---|
| trials_PhaseA_Set3_all.csv | the 30 saved Set 3 rows (87 columns) |
| raw/{trials,timeseries,paths}/ | per-trial data for the 30 saved runs |
| raw/costmaps/ | costmaps for all 32 attempts (incl. 2 discarded) |
| logs/ | run log, 6-set plan + setup, discards, events, candidates, sessions, checks |
| map/ | edited map + original |
| snapshot/paper_data_2026-12-12_set3_pi.tar.gz | full copy of ~/paper_data on the Pi (same file as the Pi archive) |
