# T11f-prep notes: s12 held-out evaluation, everything prepared, nothing run on s12

Status: prepared 2026-11-26, between about 20:02 and 20:25 IST (shell clock). No replay, localizer, VO, VIO or driver run touched s12. Read from the s12 recording: `groundtruth.tum`, `floors.csv`, `meta.yaml`,
`SHA256SUMS` (through the generator and the hashing), and the bag's `/clock` through `run_kidnap_trials.bag_offset` / `prep_start.py` (the generator's play_s conversion). No image, no
other topic. No manifest `.sha256` was written to `freeze/` (the planner generates it at sign-off). Nothing in `heldout_s11/`, `heldout/`, `src/`, `install*/`, `data/sim/` was modified.

## 1. Trials: generator command, outputs

UNCHANGED s11 generator, run from the s11 directory first, then again from the copy in `heldout_s12/kidnap/` (same output bytes, deterministic):
```
source /opt/ros/jazzy/setup.bash; source install/setup.bash          # no ROS_DOMAIN_ID needed (prep_start.py only reads the bag file)
python3 data/results/phase4/heldout_s11/kidnap/make_trials_s11.py data/sim/three_floor_identical/s12 <scratch out dir> --seed 20261128
```
The generator writes `trials_s11.yaml`, `trials_unmapped_s11.yaml`, `trials_s11.md` (named after s11; the ids come from the recording name: `cold_s12_*`, `kidnap_s12_*`, `unm_s12_*`).
They were copied, renamed, into `kidnap/` (content unchanged: the files mention `make_trials_s11.py` and seed 20261128 inside):

| file | sha256 |
|---|---|
| `kidnap/trials_s12.yaml` | `bc2f8c5fae3825b5aed4caf0df09074f8963f6d41b8f30bb94c88f2d9e865d56` |
| `kidnap/trials_unmapped_s12.yaml` | `f80a0d48f1729baf6b75c5d707bf00267314a8dda05e4558cc9ccf16e0c58ce0` |
| `kidnap/trials_s12.md` | `c8b376151b69e8440daefaf3de9e2e248a24145d9a8b8a7799d297a1f5265a78` |

Byte-identical copies from `heldout_s11/kidnap/` (sha256 equal to the s11 originals, `cmp` clean; the first five also equal the hashes in `manifest_s11.md`, `audit_trials_vs_mask.py` was not hashed in s11):
`make_trials_s11.py` `03cb2747...b367` (name kept: `audit_trials_vs_mask.py` imports it), `mapped_mask.py` `80df6d3e...d6c`, `mapped_mask.json` `93ab8635...7c`,
`run_unmapped_trials.py` `87ec7723...dc2`, `eval_unmapped.py` `fe26fc5d...117`, `audit_trials_vs_mask.py` `2c119d7a...969`.

Generator output (NOTE/SHORTFALL lines): exactly one, `NOTE kidnap floor 0: only 4 of 5 starts fit at >= 15 s, relaxing to >= 10 s for this floor` (kidnap floor 0: 56 candidates in t 50-105,
max packing 4 at >= 15 s, 6 at >= 10 s; placed 5, min gap 10 s, median 12 s). No SHORTFALL. Counts: main set 15 cold + 15 kidnap, 5 per floor and kind; unmapped set 6 (the maximum), from 3 visits.

| kind | floor 0 | floor 1 | floor 2 |
|---|---|---|---|
| cold t0 [s] | 48, 63, 81, 96, 111 | 163, 188, 217, 356, 387 | 465, 490, 578, 597, 614 |
| kidnap tk [s] | 55, 68, 80, 93, 103 (gap rule 10 s) | 174, 200, 226, 241, 372 | 479, 567, 582, 597, 612 |
| unmapped t0 [s] (exit_t) | - | N2 274, 300 (304.12); N3 324, 336 (341.64) | S2 536, 546 (550.60) |

Unmapped play_s (bag s) / play_sim_s: unm_01 58/53, unm_02 30/27, unm_03 44/40, unm_04 31/28, unm_05 41/37, unm_06 30/27.

Information-only checks (not part of the freeze):
- `mapped_mask.py --selftest` (on a scratch copy of the mask, so the frozen file cannot be rewritten): all cases ok, `selftest: all cases ok`.
- `audit_trials_vs_mask.py` on the s12 trials: `0 of 30 trials of s12 touch an unmapped room in their coverage window`. Unmapped GT before the kidnap window (full mode replays from the bag start):
  kidnap_s12_01..09: 0.0 s; kidnap_s12_10 and _11: 56.3 s (f1 N2 273.3-304.1 + f1 N3 316.2-341.6); kidnap_s12_12..15: 81.7 s (adds f2 S2 525.2-550.6).
- N2 -> N3 overlap (route property, T11b disclosure (d); only ~12 s of corridor between the N2 exit at GT 304.12 and the N3 entry at 316.2). Sim window of each unmapped trial = [t0, t0 + play_sim_s]:
  **unm_s12_01** (N2, t0 274, window to 327.0): N2 274.0-304.1 then **N3 316.2-327.0 (10.8 s inside N3)**; **unm_s12_02** (N2, t0 300, window to 327.0): N2 300.0-304.1 then **N3 316.2-327.0 (10.8 s)**.
  The other four stay in their own room only: unm_03 (N3 324-364: N3 324.0-341.6), unm_04 (N3 336-364), unm_05 (S2 536-573), unm_06 (S2 546-573). So 2 of 6 unmapped-start trials (one visit, N2) also run into N3.
  The SECONDARY criterion counts a wrong pose at any time after t0, also inside N3.
- Other information (generator-side GT + map keyframes only): no main-set trial window has GT in the stairwell or the elevator shaft (0.0 s in all 30 run windows; s11 had four such trials).
  Distance of the GT to the nearest mapping keyframe of the true floor over the run window (cold [t0, t0+22], kidnap [tk-12, tk+28]): max 4.1-9.4 m in every window except cold_s12_11 (0.34 m);
  seconds more than 1.5 m from every keyframe: cold 4.3-22.0 s (cold_s12_11: 0.0), kidnap 14.4-29.7 s, all of it inside the mapped rooms N1 / S0 / S1 (checked by room: none in the corridor). The route visits every enterable mapped room deep (by design, plan "s12 route rules"), the
  mapping keyframes there end ~0.85 m inside the door: nearly every window includes the "far from the mapping path" situation of the slow recoveries recorded in T11a (s10 floor 2, s11 cold_07 / kidnap_01 / kidnap_07). This is relevant for
  Fix 1 (radius 1.5 m) and Fix 3 (1.3 m), and for how many "slow but safe" cases to expect.
- kidnap_s12_07 and kidnap_s12_10 use the same GT sample as the wrong pose (floor-frame xy -4.986, 3.107; different random yaw). Allowed by the generator rules.

## 2. Differences from the s11 files

| s12 file | vs s11 |
|---|---|
| `kidnap/{make_trials_s11.py, mapped_mask.py, mapped_mask.json, run_unmapped_trials.py, eval_unmapped.py, audit_trials_vs_mask.py}` | none (byte-identical) |
| `kidnap/trials_s12.{yaml,md}`, `kidnap/trials_unmapped_s12.yaml` | same generator and format; new recording, seed 20261128 (s11: 20261127); ids `*_s12_*`; 372 changed yaml lines |
| `kidnap/count_wrong_whole.py` | NEW, adapted from `data/results/phase4/t11d_smoke/count_wrong_whole.py` (32 -> 121 lines): same conventions (eval_kidnap's loader, wrong = world error > 1 m, exposure with the 0.25 s hold cap, episodes with gap < 1 s); now importable (`analyse`, `report`), recording / root / prefix are arguments (the original hard-coded the s11 GT and `/home/aradhy/...`), the injected pose is counted separately (stamp in [tk-0.01, tk+0.25] on the kidnap floor, floor-frame xy within 0.05 m of the injected pose), "before tk" = stamp < tk and "at/after tk" = stamp >= tk (the localizer publishes its own, also wrong, pose with the same stamp tk right after the injected one). Checked against the original on kidnap_s11_14 (314 wrong = 1 injected + 313) and kidnap_s11_01 (170 = 1 + 169). |
| `run_kidnap_heldout_s12.sh` | driver; 132 -> 262 lines, diff = 25 lines removed/changed, 155 added/changed. Changed: (1) header comment; (2) `H=`, `MAN`, `REC`, `TRIALS`, `UTRIALS` names and the recording s11 -> s12; (3) the REFUSED / echo texts and the comment `for s12`; (4) the system guard calls `freeze/compare_system_s12.sh --quiet` instead of `compare_system_s10.sh` (message: "differs from the frozen fixed build install_p4fix"); (5) the comment above the clean-env wrapper (no more install_vio5 overlay; the wrapper line itself was unchanged by the worker, but see "Planner edit at review" at the end: the planner later added -u VIO_PREFIX -u VIO -u PHASE3); (6) the done-check block (below). Identical after renaming: modes `full,lidar_hyp,legacy`, `UMODES`, `DOMAINS=91,92`, HELDOUT_RUN / FREEZE_MANIFEST / canonical-manifest / `sha256sum -c` / SHA256SUMS guards, `check_domains`, `move_aside`, the `CLEAN=(env -u ...)` wrapper, the two runner invocations, the two eval commands (checked with a normalizing diff). |
| `freeze/make_manifest_s12.sh` | modelled on `make_manifest_s11.sh` (90 -> 91 lines): see section 4. |
| `freeze/compare_system_s12.sh` | replaces `compare_system_s10.sh` (87 -> 96 lines): different purpose (install/ vs install_p4fix/), see section 4. |
| `freeze/manifest_s12.md` | DRAFT, modelled on `manifest_s11.md`; no `.sha256`. |

## 3. Done-check block of the driver (`kidnap/done_check.txt` = parts (a), (b), (c))

- (a) `FIRST-PLANNED RULE (as s11):` the s11 block's code unchanged (only the argument unpacking line and one header `print` were added).
- (b) `OWNER'S ACCEPTANCE RULE (decided 2026-11-26 before the freeze)`, full mode, cold and kidnap each: (1) successes >= 13/15; (2) every non-success slow but safe; (3a) false accepts (b) = 0 and
  (3b) wrong-pose exposure after a detection <= 3.0 s for all trials of the kind; SECONDARY (unmapped, full) 0 trials with a wrong pose after t0 (taken from part (a)); PASS / FAIL per sub-condition and overall.
  Fields from `results.json` (eval_kidnap.py): kidnap `success`, `recovery_time` (first good pose after tk, the detection and the first wrong pose), `n_wrong_after_recovery`, `false_accept` (= (b)),
  `exposure_post_detection_s`; cold `success`, `time_to_fix`, `false_accept` (any wrong pose after t0: cold has no detection event to excuse it), `exposure_s`; unmapped `n_wrong` (results_unmapped.json).
  Interpretation choices (the planner should confirm):
  - "correct pose" = eval_kidnap's own good pose (<= 0.3 m / 5 deg on the true floor), not the looser 1 m of the task text; "wrong" = > 1 m as in the eval. "Before the scored window ends" = within 22 s of t0 (cold play window) /
    28 s of tk (kidnap window tk-12 .. tk+28); poses only exist inside the replay, so this never rejects a pose that exists.
  - A kidnap non-success without a recovery (`recovery_time` None: never recovered, no pose, or "no visible effect") is NOT slow-but-safe (conservative).
  - Cold: results.json lacks "wrong poses after the first good pose"; it is computed in the block from `full/<id>/poses_floor.csv` with `eval_kidnap.load_poses` for cold non-successes only. For cold, (3a) = the eval's
    false_accept (any wrong pose), so (3b) (`exposure_s`, all wrong-pose time) is implied by (3a) = 0; both are printed.
  - (3b) uses the TOTAL wrong-pose time after the detection (`exposure_post_detection_s`), which is >= the longest contiguous stretch (D1 of the plan speaks of a stretch): the stricter reading.
  - An incomplete result set (not 15 + 15, unmapped not all scored) is FAIL with "INCOMPLETE". Exceptions inside (b) / (c) are printed as `ERROR` and never hide (a).
- (c) `WHOLE-RUN WRONG POSES (reported, no criterion)`: per full-mode run (30 main + 6 unmapped) via `kidnap/count_wrong_whole.py`: wrong poses over the whole replay = injected + other, before / after tk, exposure, episodes.

Offline test: the block was extracted verbatim from the driver (`awk` between the `python3 - ... <<'PY'` line and `PY`) and run on a COPY of `heldout_s11/kidnap/` (`/tmp/claude-1000/-home-aradhy-major-slam-ws/e4749f51-9d76-4847-b84d-f50fa070cc4a/scratchpad/t11f_prep/s11copy/kidnap`, not s12), arguments pointing at the copy. Output: `.../t11f_prep/doneblock_s11_test.txt`.
- (a): lines identical to s11's `done_check.txt`: cold 14/15, kidnap 13/15 -> FAIL (failed cold_s11_07, kidnap_s11_01, kidnap_s11_07); SECONDARY 1 of 6 (unm_s11_05) -> FAIL; time-to-fix and lidar_hyp lines identical.
- (b) on the s11 pre-fix outputs: cold (1) 14/15 PASS, (2) cold_s11_07 slow but safe (correct pose 17.09 s after t0, 0 wrong after) PASS, (3a) 0 false accepts PASS, (3b) max 0.00 s PASS; kidnap (1) 13/15 PASS, (2) kidnap_s11_01 (17.60 s) and
  kidnap_s11_07 (18.89 s) slow but safe PASS, (3a) 0 PASS, **(3b) max 17.10 s (kidnap_s11_01) -> FAIL**; SECONDARY 1 of 6 -> FAIL; overall FAIL. As expected.
- (c) on s11: kidnap_s11_14: 314 wrong = 1 injected + 313 before tk (episode 554.0-585.2 s, max 16.1 m, 31.45 s); kidnap_s11_15: 324 = 1 + 323 before tk (episode 553.0-585.2 s); kidnap_s11_01: 170 = 1 + 169 after tk; 10 of 30 main-set
  runs have wrong poses beyond the injected one (01, 02, 03, 04, 09, 10, 12, 13, 14, 15); unm_s11_05: 8 wrong (584.5-585.2 s, 16.0 m); all cold runs 0.
- Also: re-scoring the copy with `eval_kidnap.py` / `eval_unmapped.py` reproduces `results.json` / `results_unmapped.json` byte for byte; an empty results directory gives FAIL / INCOMPLETE without a crash.
- NOT tested: the driver itself (it must not run; an attempt to even run its refusal paths was blocked by the permission system, so only `bash -n` and the normalizing diff were used).

## 4. Freeze scripts

- `freeze/make_manifest_s12.sh` (models `make_manifest_s11.sh`; hooks `MANIFEST_OUT`, `S12_DIR`, `ALLOW_MISSING`, `SKIP_COMPARE`; refuses to overwrite the canonical manifest without `REGENERATE=1`). Hashes: (a) s12 bag mcap + metadata, GT, floors.csv, meta.yaml, SHA256SUMS;
  (b) the map `data/maps/p3_s06b` (as s11), the three registrations, the visual DB; (c) EVERY file under `install/` (symlinks read through, `__pycache__` / `*.pyc` excluded; 1308 files; there is no install_vio5 overlay);
  (d) sources: src/include/config/launch/msg of storeyloc_{multifloor,floor_belief,reloc,map_server,vio,vo,interfaces,localization} + their CMakeLists/package.xml, the patched localizer
  `src/upstream/lidar_localization_ros2/{src,include,launch,param,CMakeLists.txt,package.xml}`, `patches/*/*.patch`, `storeyloc.repos`; (e) launch files, params, `env_localhost.sh`, dds xml;
  (f) the 8 frozen scripts of `src/storeyloc_localization/scripts/` that s11 hashed, then all of `heldout_s12/` (driver, `freeze/{compare_system_s12,make_manifest_s12}.sh`, `kidnap/*` scripts, mask, trial files incl. the md).
  Differences from s11: all of install/ instead of a hand-picked binary list; install_vio5 gone; more source packages; no `make_trials_s10` / mask-location logic; no s10 manifest comparison; `awk` de-duplication of the list (a launch file is under (d) and (e)).
  Test run into SCRATCH only (`MANIFEST_OUT=.../t11f_prep/manifest_s12_test.sha256`): `s12 SHA256SUMS verified`, `manifest verifies: 2997 entries`, manifest sha256 `7ca9ac36...d799` (scratch; changes if any listed file changes), 30 s. Nothing was written to `freeze/`.
- `freeze/compare_system_s12.sh [--quiet] [--strict] [INSTALL [FROZEN]]`: every file under `install/` (symlinks resolved) vs `install_p4fix/`: file sets, sha256, exec bit, dangling links; prints `PASS n, FAIL m`, exit 0 / 1.
  Test run now: `files compared: 1308 (install: 1308 files, 957 of them symlinks, resolved; install_p4fix: 1308 files); PASS 1308, FAIL 0`, `RESULT: PASS`. Negative test on a scratch copy with 5 injected faults (changed binary,
  extra file, missing file, lost exec bit, dangling link): all 5 reported, exit 1.
  **`__pycache__/*.pyc` are ignored by default** (`--strict` counts them): `install/` has 22 of them, `install_p4fix/` 21; the difference is `install/storeyloc_vio/share/storeyloc_vio/launch/__pycache__/vio.launch.cpython-312.pyc`, written
  at 20:02, most likely by another worker's replay loading the launch file (this prep ran no launch; python writes byte-code next to the launch file, and the evaluation's own replays do the same). With `--strict` the check FAILS today on that single file.

## 5. Flags for the planner

1. `compare_system_s12.sh` ignores `__pycache__` (see above); decide at sign-off whether that is acceptable (the manifest excludes them too).
2. The clean-env wrapper (`env -u AMENT_PREFIX_PATH ...`) is unchanged but the new `run_multifloor.sh` sources `$VIO_PREFIX/setup.bash` when `VIO_PREFIX` is set; the wrapper does not unset it. `VIO_PREFIX` is unset in the shell I used;
   the sign-off should check it in the launching shell (adding `-u VIO_PREFIX` to the wrapper would change the driver, which I was told to keep).
3. The T11 safety rules default to ON in the launch file, so `lidar_hyp` also runs with Fix 1 and Fix 2 (Fix 3 is inert without the cross-check); only `legacy` (PHASE3=1) has them off.
4. The manifest and the draft `manifest_s12.md` list hashes as of now; the manifest must be generated after T11e passes and after the last edit of any listed file (the s12 files are all final as far as I know).
5. `docs/phase4_plan.md` was not edited (not in scope).

## Planner edit at review (2026-11-26, before sign-off)
- `run_kidnap_heldout_s12.sh` line 94: the clean-env wrapper now also unsets `VIO_PREFIX`, `VIO` and `PHASE3`.
  - `VIO_PREFIX`: the new `run_multifloor.sh` sources `$VIO_PREFIX/setup.bash` when it is set (an old overlay could be loaded silently).
  - `PHASE3`: `run_kidnap_trials.py` sets `PHASE3=1` itself, for the legacy mode only.
  - This is the only change to the worker's driver.
- Sign-off decisions on the items the prep worker raised:
  - `__pycache__` files are excluded from compare/manifest (generated byte-code).
  - The owner's-rule reading is accepted as written: the eval's good pose (0.3 m / 5 deg, true floor); the window ends 22 s (cold) / 28 s (kidnap);
    total exposure after detection <= 3.0 s (the stricter reading); a kidnap without recovery is not slow-but-safe.
  - lidar_hyp runs with Fix 1/2 on (intended; Phase 4 modes). Only legacy has them off.
  - The manifest is regenerated at sign-off, after T11e passes.
