# vg-cli

Headless command-line runner over `vg-eval`. It is an internal tool for scripted experiments, regression checks and agent-driven development; people exploring the project should use the Guidance Studio or the book (see the top-level README).

```bash
cargo run -p vg-cli -- list
cargo run -p vg-cli -- run e4_eye_in_hand_contour_follow --out run.json
cargo run -p vg-cli -- compare e4_open_loop_baseline e4_eye_in_hand_contour_follow
cargo run --release -p vg-cli -- pose-reach-mc g1_pose_reach_nominal --trials 50
```

Add `--release` for speed: the closed-loop E4 run takes about 5 s in a debug build and about 0.4 s in release.

| Subcommand | What it does |
|---|---|
| `list` | List scenarios with their evidence tier. |
| `run [<scenario> \| --config cfg.json] [--seed N] [--delay-ms X] [--controller pbvs\|ibvs\|contour_closed_loop\|open_loop_baseline] [--law look_then_move\|pbvs\|ibvs\|hybrid_2_5d] [--estimator [on\|off]] [--stereo mono\|wrist\|ceiling\|dual] [--elevation-mm X] [--tilt-deg R,P] [--shading flat\|lit\|photometric] [--out log.json]` | Run a built-in scenario or a custom `ScenarioConfig` JSON exported from the Studio Editor, and optionally save its `ExperimentLog`. |
| `export-config <scenario> [--out cfg.json]` | Export an editable `ScenarioConfig` JSON template for any built-in scenario. |
| `suite [--seed N] [--strict]` | Run all `RegressionSuite` baseline/sanity scenarios and print a pass/fail table (`--strict` exits non-zero on failure). |
| `pose-reach-mc <g1 scenario> [--trials 50] [--base-seed 1000] [--laws a,b] [--estimator off\|on\|both] [--stereo mono\|wrist\|ceiling\|dual] [--elevation-mm X] [--tilt-deg R,P] [--out report.json]` | Seeded Monte Carlo comparison of guidance laws on a pose-reach scenario: prints a Markdown table (success rate with counts, error p50/p95, time to converge, loss and saturation figures) and optionally writes every trial as JSON. |
| `compare <baseline> <candidate> [--baseline-controller ...]` | Run two scenarios and print the difference. |
| `sweep <scenario> [--delays-ms 0,20,40,80,120]` | Observation-delay sweep. |
| `replay <log.json>` | Print the summary of a saved `ExperimentLog`. |
| `e2-suite [--seed N]` | Unknown-contour extraction benchmark over four shapes. |
| `e2-hybrid [--seed N] [--write-assets DIR]` | Coarse-prior vs subpixel-refined ablation with a **simulated** prior; `--write-assets` regenerates `assets/priors/*.json`. |
| `bench [--tier all\|nominal\|photometric\|timing] [--seeds N] [--base-seed N] [--out report.json]` | Multi-seed benchmark across perturbation sets. |
| `study <active-view\|uncertainty-ablation\|dynamic-estimator\|stereo-pose-reach\|stereo-glare\|photometric-polarization\|adaptive-ibvs\|bound-mpc\|fov-governor> [--seeds 30] [--base-seed N] [--shading lit\|flat\|photometric] [--out report.json]` | Reproducible multi-seed statistical study with Wilson / Student-t 95% confidence intervals and exact sign-test p-values (T9 / C9). |
| `learned-scenes` / `learned-eval` | Render the L1 study scenes (`[--shading flat\|lit] [--include-overlap]`); score frozen learned priors and `Q1a` classical glare baselines (`[--priors DIR] [--split heldout] [--shading flat\|lit] [--include-overlap] [--q1a]`). See `docs/research/learned-vision-track.md`. |
| `export-blender <scenario> [--seed N] [--frames 15] --out DIR` | Export exact workcell geometry, camera intrinsics/distortion, UR5e link poses (`blender_scene.json`), and matched `tier_b_lit/` + `tier_b_photometric/` datasets for `scripts/render_tier_c_blender.py`. |
| `l4-export-spec --out DIR` | Export `L4` part-variant specification (`scenes.json`, `blender_spec.json`, `ground_truth.json`) for `scripts/render_l4_variants_blender.py`. |
| `l4-eval [--dataset DIR] [--priors DIR] [--split dev\|heldout\|all] [--out report.json]` | Score `classical_similarity` vs. frozen `PE-Core` & `DINOv3` correspondence + Rust subpixel snapping on Tier C variants. |
| `l3-export-seq --out DIR` | Export deterministic 24-frame `L3/Q3a` sequence tracking dataset (`sequence.json`, `ground_truth.json`, `frames/`). |
| `l3-eval [--dataset DIR] [--priors DIR]` | Score `classical_template_seq` vs. frozen `vg-l3-proposals/1` sequence trackers on visible coverage, occlusion rejection, & re-acquisition. |
| `replay-dataset --manifest manifest.json [--compare baseline_manifest.json] [--out log.json]` | Replay a PNG dataset (`SyntheticImage` Tier B, `PhysicallyRendered` Tier C, or real Tier R) and optionally compare perception accuracy & coverage against a baseline dataset. |
| `diff-embedded --desktop a.json --device b.json` | Compare two logs against the desktop-vs-device tolerances. No device log exists yet. |

Scenario IDs renamed in the roadmap clean-up still work as input aliases: `e5_active_glare_avoidance` → `e4_active_glare_avoidance`, `e6_teach_repeat_rigid` → `e6_prior_guided_acquisition_moved`, `e6_teach_repeat_variant` → `e6_prior_guided_acquisition_scaled`.

Server options (`vg-server`): `--host` (default `127.0.0.1`), `--port` (default `8787`), `--static-dir <dir>`, `--robot-assets-dir <dir>` (default: `assets/robots`), `--log <ExperimentLog.json>` to preload a saved run as `replay-0`. `VG_SERVER_URL` points the Vite dev server at a different backend.
