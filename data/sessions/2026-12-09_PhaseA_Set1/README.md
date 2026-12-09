# Phase A, Set 1 (gap 40 cm): 2026-12-07 to 2026-12-09

Set 1 of 6 of the Phase A training data (30 of 180 runs). Collected with the Phase A set dashboard (/lab, "Phase A run" card).
Copied from the Pi on 2026-12-10 00:30 local.

## Protocol
- Plan: fixed copy of the seed-42 queue (`logs/phasea_plan.json`), Set k = queue items 30(k-1)+1 .. 30k. Set 1 = condition gap (40 cm), routes R1 (G2 -> G1) and R2 (G3 -> G1), 6 planners.
- Layout (`logs/phasea_setup.json`): R1 boxes at (4.82, -0.02) and (5.42, -0.02), gap open; B1-chair gap open (40 cm); way around the other side of B1 closed.
- START does: whole-map localize -> pose check (<= 0.25 m, <= 20 deg) -> clear costmaps, wait 3 s -> start cell cost < 99 -> drive with the run's fixed planner -> confirm `planner_selector` carries that planner.
- Map: `room_mj_s308` with a 7-cell phantom obstacle near G2 removed on 2026-12-09 (`map/`, original kept as `_orig_20261209`).

## Result
30/30 runs have a saved result: 29 success, 1 fail (S1-R23, R2 Theta*, manual help). All 30 went THROUGH the gap.

| Route | Planner | n | success |
|---|---|---|---|
| R1 | A* | 2 | 2 |
| R1 | Dijkstra | 1 | 1 |
| R1 | Hybrid A* | 4 | 4 |
| R1 | RRT | 2 | 2 |
| R1 | RRT* | 2 | 2 |
| R1 | Theta* | 3 | 3 |
| R2 | A* | 1 | 1 |
| R2 | Dijkstra | 1 | 1 |
| R2 | Hybrid A* | 4 | 4 |
| R2 | RRT | 3 | 3 |
| R2 | RRT* | 3 | 3 |
| R2 | Theta* | 4 | 3 |
(Set 2 completes 5 per route x planner for the gap condition.)

Start pose spread: R1 x 4.74-4.89, y -1.00 to -0.90, yaw 82-87 deg (sd x 3.8 cm); R2 x 2.67-2.73, y 0.80-0.89, yaw -3 to 2 deg (sd x 1.5 cm). Tape error 0-8 cm.

## Caveats (must be handled before the paper)
1. **Discarded attempts (10, "operator_abort")**: RRT* R2 x3 (S1-R02), Hybrid A* x5 (S1-R03, R17, R18, R19 x2), RRT x1 (S1-R07), Theta* x1 (S1-R29). Reasons not yet recorded. If they were robot/planner problems they must count as failures (e.g. Hybrid A* R2 could be 4/8, not 4/4). Only their planning/event costmaps were kept (raw/costmaps); no time series.
2. **Battery**: S1-R01, R02, R04 ran on the old ~14.6 V pack and the pre-edit map (2026-12-07); all others on a 2S LiPo (6.8-8.3 V before). Plan: redo R01, R02, R04 on the 2S pack. 8 runs ended below 7.0 V (R12, R13, R14, R17, R20, R23, R24, R25): use battery voltage as a covariate. Rule from now: start only at >= 7.2 V.
3. **Through/around filled in afterwards** for 12 runs (R03, R05-R14, R20); marked "(path fixed later by operator)" in notes.
4. All 30 runs are under session `sess_20261206_075050` (checks from 2026-12-06). New session + 4 checks before Set 2.
5. Almost no failures in this condition: use time, recoveries, stall, driven/plan length as outcomes for the gap condition.

## Files
| Path | What |
|---|---|
| trials_PhaseA_Set1_all.csv | all 30 saved Set 1 trial rows (batch PhaseA), 87 columns |
| raw/{trials,timeseries,paths}/ | per-trial data for the 30 saved runs |
| raw/costmaps/ | planning + event costmaps for all 40 attempts (incl. discarded) |
| logs/phasea_runs.json | run log: every attempt per run, passage, planner check, fixes |
| logs/phasea_plan.json, phasea_setup.json | the 6-set plan and the setup notes |
| logs/ | discarded, events, candidates, sessions, session checks, routes, tune, queue |
| map/ | edited map + original |
| snapshot/paper_data_2026-12-10_pi.tar.gz | full copy of ~/paper_data on the Pi (includes the pilot and old Phase A try) |
