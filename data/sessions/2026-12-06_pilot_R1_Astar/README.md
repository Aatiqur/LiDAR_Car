# Pilot: R1, A*, 2026-12-06

Pilot set for the planner-selection paper (Phase A protocol check). Not part of the randomized Phase A run.

- Robot: Pi 5, ROS 2 Jazzy, ESP32 bridge, RPLidar A1, operator Atiq
- Map: room_mj_s308 (see map/), room S308, tiled floor, indoor LED
- Route R1: G2 (4.86, -0.90) -> G1 (5.39, 0.86), planner A* (Nav2 NavFn GridBased)
- Conditions: C0 none, C1 unmapped box, C2 gap 40 cm; 5 saved runs each = 15
- Session: sess_20261206_075050. Checks passed: gyro, localization, odom 1 m, spin 360 (session_checks.csv, session_checks_notes.md)
- Motor tune FROZEN at 16.62 V for all 15 runs (unfrozen after the set, 23:16 local)

## Result
15/15 success (C0 5/5, C1 5/5, C2 5/5).

## Caveats for the paper
- Runs were blocked by planner (all A*), not randomized: use as pilot, not for IPS.
- Battery before ranged 14.98-16.6 V.
- Final AMCL error (~20 cm) is much larger than tape error (~3 cm).
- Unsaved runs are listed in discard_log.csv. Two were valid runs that the operator chose not to save (one success, one failure); report them.

## Files
| Path | What |
|---|---|
| trials_pilot_R1_Astar.csv | 15 saved trials, all 87 columns |
| discard_log.csv | every unsaved or lost run today, with reason |
| raw/trials/ | per-trial JSON: candidates, features, trajectory |
| raw/timeseries/ | per-trial 10 Hz time series |
| raw/paths/, raw/costmaps/ | executed plan and planning costmap per trial |
| logs/ | session, checks, candidates, events, server discard list, routes, tune, queue |
| map/ | room_mj_s308.yaml/.pgm |
| snapshot/ | full copy of ~/paper_data from the Pi at 23:20, 2026-12-06 |

Spreadsheet view: https://claude.ai/artifact/JVifwikZdJjDCfaoQYXF6g
