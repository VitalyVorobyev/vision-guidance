# vg-cli

Headless command-line runner over `vg-eval`. It is an internal tool for scripted experiments, regression checks and agent-driven development; people exploring the project should use the Guidance Studio or the book (see the top-level README).

```bash
cargo run -p vg-cli -- list
cargo run -p vg-cli -- run e4_eye_in_hand_contour_follow --out run.json
cargo run -p vg-cli -- compare e4_open_loop_baseline e4_eye_in_hand_contour_follow
cargo run --release -p vg-cli -- pose-reach-mc g1_pose_reach_nominal --trials 50
cargo run --release -p vg-cli -- regress --check
```

Add `--release` for speed: the closed-loop E4 run takes about 5 s in a debug build and about 0.4 s in release.

| Subcommand | What it does |
|---|---|
| `list` | List scenario presets with their evidence tier and category (`show` = Studio showcase, `regr` = regression set). |
| `run [<scenario> \| --config cfg.json] [--seed N] [--delay-ms X] [--controller pbvs\|ibvs\|contour_closed_loop\|open_loop_baseline] [--law look_then_move\|pbvs\|ibvs\|hybrid_2_5d] [--estimator [on\|off]] [--stereo mono\|wrist\|ceiling\|dual] [--elevation-mm X] [--tilt-deg R,P] [--out log.json]` | Run a built-in scenario or a custom `ScenarioConfig` JSON exported from the Studio Editor, and optionally save its `ExperimentLog`. The overrides go through `vg_eval::ScenarioOverrides`, the same path as the server's `POST /api/run`: a negative `--delay-ms` counts as 0, and on a G1 scenario `--delay-ms` replaces the staged latency model. |
| `export-config <scenario> [--out cfg.json]` | Export an editable `ScenarioConfig` JSON template for any built-in scenario. |
| `regress [--check \| --bless] [--filter S] [--skip-mc] [--baseline PATH] [--rel-tol 0.02] [--abs-tol 0.005] [--wall-factor F] [--out report.json]` | Performance-regression set: runs the gate of every preset (23 showcases and 19 regression presets) at its own seed, plus fixed-seed pose-reach Monte Carlo on `g1_pose_reach_nominal` and `g1_pose_reach_calib_mismatch` (base seed 1000, 10 trials per law variant, all 7 variants), and prints a Markdown table. `--check` compares pass/fail and the tracked metrics with `crates/vg-eval/regression/baseline.json` (default path) and exits non-zero on any difference outside `abs + rel·\|baseline\|`; `--wall-factor F` also fails a case whose wall time exceeds `F · baseline + 200 ms`, except the cases that run on every core and whose wall time therefore depends on the machine's core count: the Monte Carlo cases and the four G7 presets (their mesh renderer uses `render_threads: 0`; `vg_eval::regression::wall_time_scales_with_cores`). `--bless` overwrites the baseline (full runs only, release build). `--filter` keeps cases whose id contains `S`; `--skip-mc` drops the Monte Carlo cases. Baseline: 44 cases; the whole command took 73 s in release on the 12-core development Mac (M4 Pro) on 2026-12-08, measured while other jobs loaded the machine. Two cases fail their gate by design and the baseline records it: `e5_laser_calib_mismatch` and `g1_pose_reach_calib_mismatch` (default PBVS law). CI job `regress` runs `regress --check --wall-factor 8`. |
| `pose-reach-mc <g1 scenario> [--trials 50] [--base-seed 1000] [--laws a,b] [--estimator off\|on\|both] [--stereo mono\|wrist\|ceiling\|dual] [--elevation-mm X] [--tilt-deg R,P] [--out report.json]` | Seeded Monte Carlo comparison of guidance laws on a pose-reach scenario: prints a Markdown table (success rate with counts, error p50/p95, time to converge, loss and saturation figures) and optionally writes every trial as JSON. |
| `compare <baseline> <candidate> [--baseline-controller ...]` | Run two scenarios and print the difference. |
| `sweep <scenario> [--delays-ms 0,20,40,80,120]` | Observation-delay sweep. |
| `replay <log.json>` | Print the summary of a saved `ExperimentLog`. |
| `e2-suite [--seed N]` | Unknown-contour extraction benchmark over four shapes. |
| `e2-hybrid [--seed N] [--write-assets DIR]` | Coarse-prior vs subpixel-refined ablation with a **simulated** prior; `--write-assets` regenerates `assets/priors/*.json`. |
| `bench [--tier all\|nominal\|photometric\|timing] [--seeds N] [--base-seed N] [--out report.json]` | Multi-seed benchmark across perturbation sets. |
| `study <dynamic-estimator\|stereo-pose-reach\|stereo-glare\|photometric-polarization\|bound-mpc\|fov-governor\|g7-feedforward> [--seeds 30] [--base-seed N] [--shading lit\|flat\|photometric] [--out report.json]` | Reproducible multi-seed statistical study with Wilson / Student-t 95% confidence intervals and exact sign-test p-values (T9 / C9). The studies `active-view`, `uncertainty-ablation` and `adaptive-ibvs` were removed with their controllers (negative results; numbers kept in `docs/dev/status.md`). `stereo-glare` compares `mono_fixed` with `wrist_stereo` on `e4_specular_glare`. `g7-feedforward` runs `g7_dome_conveyor_wobble` with and without the follower's velocity feedforward over seeded workpiece placements (`--seeds 10`). |
| `g7-cold-start [g7 scenario] [--trials 50] [--base-seed 6700] [--placement-mm 25] [--out report.json]` | G7 cold-start detection Monte Carlo: seeded placements of the scenario's workpiece (any yaw), one tier B image each from the start camera; counts right (within 1.5 mm / 1.0°), ambiguous and confidently wrong detections with Wilson bounds. Default scenario `g7_snowflake_turntable_tilt`. |
| `learned-scenes` / `learned-eval` | Render the L1 study scenes (`[--shading flat\|lit] [--include-overlap]`); score frozen learned priors and `Q1a` classical glare baselines (`[--priors DIR] [--split heldout] [--shading flat\|lit] [--include-overlap] [--q1a]`). See `docs/research/learned-vision-track.md`. |
| `export-blender <scenario> [--seed N] [--frames 15] --out DIR` | Export exact workcell geometry, camera intrinsics/distortion, UR5e link poses (`blender_scene.json`), and matched `tier_b_lit/` + `tier_b_photometric/` datasets for `scripts/render_tier_c_blender.py`. |
| `l4-export-spec --out DIR` | Export `L4` part-variant specification (`scenes.json`, `blender_spec.json`, `ground_truth.json`) for `scripts/render_l4_variants_blender.py`. |
| `l4-eval [--dataset DIR] [--priors DIR] [--split dev\|heldout\|all] [--out report.json]` | Score `classical_similarity` vs. frozen `PE-Core` & `DINOv3` correspondence + Rust subpixel snapping on Tier C variants. |
| `l3-export-seq --out DIR` | Export deterministic 24-frame `L3/Q3a` sequence tracking dataset (`sequence.json`, `ground_truth.json`, `frames/`). |
| `l3-eval [--dataset DIR] [--priors DIR]` | Score `classical_template_seq` vs. frozen `vg-l3-proposals/1` sequence trackers on visible coverage, occlusion rejection, & re-acquisition. |
| `replay-dataset --manifest manifest.json [--compare baseline_manifest.json] [--out log.json]` | Replay a PNG dataset (`SyntheticImage` Tier B, `PhysicallyRendered` Tier C, or real Tier R) and optionally compare perception accuracy & coverage against a baseline dataset. |
| `diff-embedded --desktop a.json --device b.json` | Compare two logs against the desktop-vs-device tolerances. No device log exists yet. |

Flag values are checked by `clap`: an unknown value is a usage error that lists the accepted ones. `--stereo` also accepts the wire names `wrist_stereo`, `ceiling_stereo` and `dual_stereo`; `run --estimator` also accepts `true` / `false`.

Old scenario IDs still work as input aliases: `e4_active_glare_avoidance` and `e5_active_glare_avoidance` → `e4_specular_glare` (the same glare scene with a fixed perpendicular view and the nominal policy; the active-view controller was removed), `e6_teach_repeat_rigid` → `e6_prior_guided_acquisition_moved`, `e6_teach_repeat_variant` → `e6_prior_guided_acquisition_scaled`.

Server options (`vg-server`): `--host` (default `127.0.0.1`), `--port` (default `8787`), `--static-dir <dir>`, `--robot-assets-dir <dir>` (default: `assets/robots`), `--log <ExperimentLog.json>` to preload a saved run as `replay-0`. `VG_SERVER_URL` points the Vite dev server at a different backend.

Benchmarks (criterion, release): `cargo bench -p vg-eval --bench g7_hot_paths` times the G7 per-frame hot paths — one 640 × 480 mesh render of each workpiece on one thread and on all cores, one `track_object_pose` solve and one cold-start `detect_object_pose` (`crates/vg-eval/benches/g7_hot_paths.rs`). Compare two versions with `-- --save-baseline before` and `-- --baseline before`; numbers are in `docs/dev/status.md`.
