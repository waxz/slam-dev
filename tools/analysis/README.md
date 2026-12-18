# Analysis scripts (December 2026)

Research scripts from the evaluation round summarised in `docs/findings-2026-12.md` and `docs/benchmark.md`. They read runs (TUM trajectories,
`events.jsonl`, `graph.txt`) and the Freiburg data (`/mnt/disk-1/datasets/freiburg/...` on the original machine) and
write under `work/`; adjust the paths at their top. Each script's docstring or first lines say what it does.

They import the evaluation modules from `scripts/`. `gmap2tum.py` and `clf_with_odom.py` are the GMapping helpers.
