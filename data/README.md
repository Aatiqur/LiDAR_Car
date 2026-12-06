# data

- `sessions/` — new paper data. One folder per session, named `YYYY-MM-DD_<what>` (for example `2026-12-06_R8_baseline`). Put the unzipped "Download Folder (.zip)" from the /lab page here.
- `archive/` — old data, not used in the paper:
  - `old_paper_data_20261206/` — trials from 2026-11-11 and 2026-12-02/04, removed from the Pi on 2026-12-06.
  - `gggg_demo_20261202/` — early 7-run Dijkstra doorway demo.
  - `root_duplicates/` — SLAM web files that were duplicated at the repo root (identical copies are in `raspi_backup/robot_web/`).

Analysis: `python3 scripts/analyze_paper.py data/sessions/<session>`
