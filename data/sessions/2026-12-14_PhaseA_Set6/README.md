# Phase A, Set 6 (static unmapped box): 2026-12-14

Set 6 of 6 of the Phase A training data (runs 151-180 of 180; completes all 180 Phase A runs). Copied from the Pi on 2026-12-14 (`~/paper_data/archives/PhaseA_Set6_complete_20261213_152129.tar.gz`). Same procedure as Sets 1-5 (see `../2026-12-09_PhaseA_Set1/README.md` and `../2026-12-13_PhaseA_Set5/README.md`).

## Layout (all 30 runs; C1, same as Set 5)
- R1 box: one box at (5.12, -0.02), on the R1 path (where the Set 1-2 gap was).
- R2 box: one box at (3.90, 0.10), on the median R2 driven path of Sets 3-4 (~0.6 m free on both sides). From G3: 1.10 m toward G1, then 0.72 m to the right.
- Both boxes stay in place for every run (R1 and R2). B1 and the boards removed; room furniture as mapped.
- R1: G2 -> G1, R2: G3 -> G1, robot front facing G1. Map `room_mj_s308` (edited 2026-12-09). Boxes are not in the map.

## Result
30/30 runs saved: **25 success, 5 fail**, no manual help. Time 11.6-50.1 s, recoveries 0-2.
8 discarded attempts (all `R2: G3->G1`, `operator_abort` in `logs/discarded.csv`): S6-R01 x2 (`RRT`), S6-R05 x1 (`ThetaStar`), S6-R19 x2 (`ThetaStar`), S6-R26 x1 (`RRTStar`), S6-R29 x2 (`ThetaStar`).

| Route | Planner | success / n |
|---|---|---|
| R1 | A* | 2/2 |
| R1 | Dijkstra | 2/2 |
| R1 | Hybrid A* | 1/3 |
| R1 | RRT | 2/3 |
| R1 | RRT* | 1/1 |
| R1 | Theta* | 4/4 |
| R2 | A* | 0/0 |
| R2 | Dijkstra | 3/3 |
| R2 | Hybrid A* | 2/2 |
| R2 | RRT | 3/4 |
| R2 | RRT* | 3/3 |
| R2 | Theta* | 2/3 |

(Together with Set 5, this completes 5/5 per `route x planner` cell across the 60 static-box C1 runs: `55/60` success overall; across all `180` Phase A runs in `trials_PhaseA_ALL_180.csv`: `none` `60/60`, `gap` `58/60`, `static_unmapped` `55/60` = `173/180`.)

### Failures recorded (5)
- `S6-R02` (`20261213_142216`, `R1`, `Hybrid A*`): Nav2 `Reached goal`, tape error `0.18 m` (> `0.12 m` threshold) -> `fail`.
- `S6-R10` (`20261213_143711`, `R2`, `RRT`): `Stopped: travelled too far`, tape error `0.25 m` -> `fail`.
- `S6-R17` (`20261213_144703`, `R1`, `Hybrid A*`): `Nav2 failed` (oscillated back and forth around goal), tape error `0.06 m` -> `fail`.
- `S6-R19` (`20261213_145403`, `R2`, `Theta*`): `Stopped: travelled too far` (oscillated around goal), tape error `0.15 m` -> `fail`.
- `S6-R25` (`20261213_150421`, `R1`, `RRT`): `Stopped: travelled too far` (oscillated around goal), tape error `0.13 m` -> `fail`.

## Caveats & Notes
- Path / passage field: `predefined path` for 25 runs; **`did not follow predefined path` for `S6-R11` (`20261213_143925`, R2 RRT*)**; unset for the 4 runs that failed before reaching goal (`S6-R10`, `S6-R17`, `S6-R19`, `S6-R25`).
- Battery before: `10.86-11.88 V` (`battery_v_after` `10.81-11.84 V`, except `S6-R17` `20261213_144703` where `battery_v_after` was entered as `1.44 V` — likely a typo for `11.44 V` since `battery_v_before = 11.47 V`).
- Start pose spread: R1 `x 4.79-4.80`, `y -0.99 to -0.94`, `yaw 84-91 deg`; R2 `x 2.69-2.78`, `y 0.80-0.89`, `yaw -5 to 1 deg`.
- Session: `sess_20261206_075050`.

## Files
| Path | What |
|---|---|
| `trials_PhaseA_Set6_all.csv` | the 30 saved Set 6 rows (87 columns) |
| `trials_PhaseA_ALL_180.csv` | all 180 Phase A trials combined (Sets 1-6) |
| `raw/{trials,timeseries,paths}/` | per-trial data for the 30 saved Set 6 runs |
| `raw/costmaps/` | costmaps for all 38 Set 6 attempts (incl. 8 discarded) |
| `logs/` | run log, 6-set plan + setup, discards, events, candidates, sessions, checks, tune |
| `map/` | edited `room_mj_s308` + original 2026-12-09 backup |
| `snapshot/paper_data_2026-12-14_set6_pi.tar.gz` | full copy of `~/paper_data` on the Pi (identical to Pi archive `PhaseA_Set6_complete_20261213_152129.tar.gz`) |
