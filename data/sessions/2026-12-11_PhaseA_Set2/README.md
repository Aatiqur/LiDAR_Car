# Phase A, Set 2 (gap 40 cm): 2026-12-11

Set 2 of 6 of the Phase A training data (runs 31-60 of 180). Restarted from Run 1 on 2026-12-11; an earlier partial try (13 runs) is kept on the Pi as batch `PhaseA_S2_try1_20261211` and is NOT part of this set.
Copied from the Pi on 2026-12-12. Same layout and procedure as Set 1 (see ../2026-12-09_PhaseA_Set1/README.md).

## Layout (all 30 runs)
- R1 boxes at (4.82, -0.02) and (5.42, -0.02), gap between them open (40 cm)
- B1-chair gap open (40 cm); way around the other side of B1 closed
- R1: G2 -> G1, R2: G3 -> G1, robot front facing G1. Map `room_mj_s308` (edited 2026-12-09).

## Result
30/30 runs saved: 29 success, 1 fail (S2-R05, R1 RRT*, manual help, cause "other").

| Route | Planner | success / n |
|---|---|---|
| R1 | A* | 3/3 |
| R1 | Dijkstra | 4/4 |
| R1 | Hybrid A* | 1/1 |
| R1 | RRT | 3/3 |
| R1 | RRT* | 2/3 |
| R1 | Theta* | 2/2 |
| R2 | A* | 4/4 |
| R2 | Dijkstra | 4/4 |
| R2 | Hybrid A* | 1/1 |
| R2 | RRT | 2/2 |
| R2 | RRT* | 2/2 |
| R2 | Theta* | 1/1 |
Set 1 + Set 2 together give 5 runs per route x planner for the gap condition.

Start pose spread: R1 x 4.78-4.88, y -1.00 to -0.90, yaw 71-92 deg; R2 x 2.68-2.74, y 0.80-0.90, yaw -4 to 1 deg.
All runs: complete files (time series, 6 candidates, path, costmap, events), planner confirmed.

## Caveats
1. **Battery: a different pack again.** Battery before was 11.0-12.3 V (looks like a 3S pack), vs 2S (6.8-8.3 V) for most of Set 1 and ~14.6 V for S1-R01/R02/R04. PWM is rescaled per run from the entered voltage, but the pack changed between sets: report it and use battery voltage as a covariate.
2. **Through/around:** 27 through, 1 around (S2-R14, R1 Dijkstra), 2 not filled in (S2-R07 R1 RRT, S2-R08 R1 A*).
3. **12 discarded attempts** ("operator_abort"): R01, R03, R05, R08, R15, R16, R22 x1, R10 x2, R26 x3 (R26 = R2 RRT*). Reasons not recorded; only their costmaps were kept (raw/costmaps).
4. All runs still under session `sess_20261206_075050` (checks from 2026-12-06).
5. R1 start yaw spread is wider than Set 1 (71-92 deg vs 82-87 deg).

## Files
| Path | What |
|---|---|
| trials_PhaseA_Set2_all.csv | the 30 saved Set 2 rows (87 columns) |
| raw/{trials,timeseries,paths}/ | per-trial data for the 30 saved runs |
| raw/costmaps/ | costmaps for all 42 attempts (incl. discarded) |
| logs/ | run log, 6-set plan + setup, discards, events, candidates, sessions, checks |
| map/ | edited map + original |
| snapshot/paper_data_2026-12-12_pi.tar.gz | full copy of ~/paper_data on the Pi (same as the Pi archive) |
