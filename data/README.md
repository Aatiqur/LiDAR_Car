# data

- `sessions/` — new paper data. One folder per session, named `YYYY-MM-DD_<what>` (for example `2026-12-06_R8_baseline`). Put the unzipped "Download Folder (.zip)" from the /lab page here.
- `archive/` — old data, not used in the paper:
  - `old_paper_data_20261206/` — trials from 2026-11-11 and 2026-12-02/04, removed from the Pi on 2026-12-06.
  - `gggg_demo_20261202/` — early 7-run Dijkstra doorway demo.
  - `root_duplicates/` — SLAM web files that were duplicated at the repo root (identical copies are in `raspi_backup/robot_web/`).

- `exports/` — zips made for sharing (Phase A Set 1, Set 2).

## Sessions (paper data)
| Folder | What | Use |
|---|---|---|
| `2026-12-06_pilot_R1_Astar` | pilot, R1 A*, 15 runs | pilot only |
| `2026-12-06_PhaseA_part1` | first Phase A try (renamed PhaseA_try1) | not used |
| `2026-12-09_PhaseA_Set1` | Phase A Set 1, gap 40 cm, 30 runs | training |
| `2026-12-11_PhaseA_Set2` | Phase A Set 2, gap 40 cm, 30 runs | training |
| `2026-12-12_PhaseA_Set3` | Phase A Set 3, no obstacle, 30 runs | training |
| `2026-12-12_PhaseA_Set4` | Phase A Set 4, no obstacle, 30 runs | training |
| `2026-12-13_PhaseA_Set5` | Phase A Set 5, static unmapped box, 30 runs | training |
| `2026-12-14_PhaseA_Set6` | Phase A Set 6, static unmapped box, 30 runs (completes 180) | training |

Each Phase A folder has: `trials_PhaseA_SetN_all.csv` (87 columns), `raw/` (trials, timeseries, paths, costmaps), `logs/` (run log, plan, setup, discards, events, candidates, sessions, checks), `map/`, `snapshot/` (full Pi copy) and a README with results and caveats.

Analysis: `python3 scripts/analyze_paper.py data/sessions/<session>`
