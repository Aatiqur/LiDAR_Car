# Phase A, part 1: 2026-12-06 evening to 2026-12-07 00:46

First Phase A session (training data for the planner selector). Stopped by the operator at 00:46 local, 2026-12-07.
**Resume from "Where to restart" below.**

## Protocol (unchanged)
- 180 trials = routes R1 (G2 -> G1), R2 (G3 -> G1) x conditions C0 none, C1 static unmapped box, C2 gap 40 cm x 6 planners x 5 reps
- Planner and route shuffled inside each condition block, seed 42 (`logs/queue.json`). First block is C2 gap.
- Landmarks: G1 (5.39, 0.86), G2 (4.86, -0.90), G3 (2.80, 0.82)
- `/lab/start` x, y = **goal G1 (5.39, 0.86)**, not the start
- Motor tune is unfrozen; the server rescales PWM to the `battery_v` given per trial
- Success = Nav2 reached goal AND tape error <= threshold AND no manual help

## Setup per trial (operator briefing format)
| Route | Start | Robot front points at | R1 box gap (boxes at (4.82,-0.02), (5.42,-0.02)) | B1-chair gap (B1 at (4.10, 0.37)) |
|---|---|---|---|---|
| R1 gap | G2 | G1, through the gap between the two R1 boxes | open | open (keep as is) |
| R2 gap | G3 | G1 | open | open, **every other way around B1 must be closed** |

## Saved trials (`trials_PhaseA_part1.csv`, 8 rows)
| # | Trial ID | Route | Planner | Result | Driven m | Tape cm | Batt after V | Note |
|---|---|---|---|---|---|---|---|---|
| 1 | 20261206_124536 | R2 | Theta* | success | 3.64 | 4 | 16.1 | through B1-chair gap, but started facing south (G3 heading wrong) |
| 2 | 20261206_125202 | R2 | RRT* | success | 5.11 | 0 | 14.6 | went AROUND B1, not through the gap |
| - | 20261206_130510 | R1 | Hybrid A* | **void** | 4.94 | - | - | started at G3, not G2 (operator placement); placeholder values |
| 3 | 20261206_131909 | R1 | Hybrid A* | fail | 1.46 | 30 | 14.2 | Nav2 failed near gap (cause F1). See caveat below. |
| 4 | 20261206_132240 | R2 | RRT* | fail | 5.66 | 5 | 14.1 | went AROUND B1 and needed a push (manual help, cause F2) |
| 5 | 20261206_133201 | R1 | Dijkstra | success | 2.75 | 2.2 | 14.0 | went AROUND the R1 box pair |
| - | 20261206_133526 | R1 | Hybrid A* | **void** | 4.30 | - | 14.0 | stopped by travel limit; voided at operator request |
| - | 20261206_133717 | R1 | Hybrid A* | **void** | 0.09 | - | 14.0 | Nav2 failed at 0.6 s; voided at operator request |

Discarded (not saved, in `logs/discarded.csv`): 20261206_130819 (Hybrid A*, interrupted, AMCL err 165 cm, robot was really at G3), 20261206_131736 (Hybrid A*, stopped by operator after 44 s stuck at gap).
Raw files for all 10 attempts are in `raw/`.

## Problems found (must fix before more data)
1. **Start cell occupied at G2 (most important).** At 00:40 every planner refused to plan from G2: Hybrid A* "Start occupied", Theta* "start or goal is an obstacle", A*/Dijkstra "failed to create plan". The live global costmap marked the robot's own cell lethal (99), with lethal blocks on both sides (x 4.2-4.8 and 5.2-5.5, y -1.4 to -0.8). The static map is free there. Lidar saw an object 0.22 m from the robot, front-right (~26 deg right). So something physical was next to G2.
   => The Hybrid A* failures/voids tonight (131909, 133526, 133717, 131736, 130819) may be caused by this, **not** by Hybrid A*. Check each run's start costmap in `raw/costmaps/` before claiming Hybrid A* cannot pass a 40 cm gap.
2. **R2 gap setup is not valid.** Robot can reach G1 by going around B1 (trials 2 and 4). R2 gap trials 1, 2, 4 need redoing after every bypass is blocked.
3. **G3 heading.** Trial 1 started facing south; R2 must start facing G1.
4. **Placement.** Operator confused G2 and G3 once (130510). Always localize with whole-map search before start; start only if within 0.25 m and 20 deg of the start.
5. Battery "before" was not re-measured for trials 3-6 (last value carried over).

## Where to restart
- Pi stack was relaunched at 00:45 (`start_all.sh 4.84 -0.94 1.5708`) and is running idle. After a Pi reboot, relaunch:
  `ROBOT_MAP=/home/shourv/maps/room_mj_s308.yaml nohup bash ~/robot_web/start_all.sh <x> <y> <yaw_rad> > /tmp/start_all.log 2>&1 &`
- Queue `pos = 6 / 180`. Next item in the server queue: **R1 . RRT . gap**.
- The **R1 . Hybrid A* . gap** slot (trial 6) was used up by voids; it still needs one valid saved run. Run it once the G2 obstacle is removed, and save the outcome whatever it is (no more voids for planner failures).

## Next steps, in order
1. Find and remove the object near G2 (front-right ~20 cm, and both sides). Only the two R1 boxes should be near the R1 route.
2. Check costmap at G2 before the first run: robot cell must be < 99. Then redo trial 6 (R1 Hybrid A* gap).
3. Inspect start costmaps of the Hybrid A* runs above; decide which become void (setup fault) vs fail (planner fault). Write the decision here.
4. Fix R2 gap: tape-measure B1-chair gap to 40 cm, block every way around B1. Redo R2 gap trials 1, 2, 4.
5. Continue the queue from pos 6, one trial per "run": localize (whole-map), check pose, clear global costmap, wait 3 s, start, then save with tape error, battery after, gap-or-around, manual help, and failure cause for fails.
6. Define the R2 C1 (static unmapped box) position before the C1 block.
7. After each session, copy data here (new folder `YYYY-MM-DD_PhaseA_partN`).
8. Battery: confirm pack type (cell count/chemistry) before running below ~14 V; the operator plans to charge at 11 V, which may be unsafe for a 4S Li-ion pack.

## Files
| Path | What |
|---|---|
| trials_PhaseA_part1.csv | 8 saved Phase A rows (incl. 3 void), all columns |
| raw/{trials,timeseries,paths,costmaps}/ | per-attempt data for all 10 attempts |
| logs/ | discarded, events, candidates, queue, sessions, checks, tune, routes |
| snapshot/paper_data_2026-12-07_0050_pi.tar.gz | full ~/paper_data copy at 00:50 |
