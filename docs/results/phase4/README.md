# Phase 4 held-out evidence (archival copies)

These are byte-identical archival copies (`cp -p`) of scripts and result summaries that ran from `data/results/phase4/...`. `data/` is git-ignored, so they are kept here to be tracked. Nothing in this folder was edited after copying.

| Folder here | Source folder (under `data/results/phase4/`) |
|---|---|
| `freeze/tunnel/`, `freeze/s10/` | `heldout/freeze/` (tunnel and kidnap manifests) |
| `freeze/s11/`, `freeze/s12/` | `heldout_s11/freeze/`, `heldout_s12/freeze/` |
| `heldout_scripts/tunnel/`, `heldout_scripts/s10/` | `heldout/run_*_heldout.sh`, `heldout/kidnap/make_trials_s10.py` |
| `heldout_scripts/s11/`, `heldout_scripts/s12/` | `heldout_s11/`, `heldout_s12/` run script plus `kidnap/*.py` |
| `runs/tunnel/` | `heldout/tunnel/` (top-level files only) |
| `runs/heldout_s10/` | `heldout/kidnap/` (summary, results, trials, logs) |
| `runs/heldout_s11/`, `runs/heldout_s12/` | `heldout_s11/kidnap/`, `heldout_s12/kidnap/` (+ `unmapped/` summaries; s12 also `PREP_NOTES.md`) |
| `runs/t11e_dev/` | `t11e_dev/` (devcheck, verdict reasons, run scripts, binary hashes) |
| `runs/s10_diagnosis/` | `s10_diagnosis/` (top-level `*.py`, `RUN.txt`) |

Not in git: `data/` itself, meaning the bags, maps, and per-trial replay outputs (`full/`, `lidar_hyp/`, `legacy/`, `c02/`, `t02/`, `eval.out`, etc.).

`COPIES.sha256` lists every copy as `<sha256>  <docs path>  <- <source path>`. To check a copy against its source, hash both and compare.
