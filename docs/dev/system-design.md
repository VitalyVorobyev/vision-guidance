# System Design

## Crate Dependency DAG

Direct workspace dependencies, as declared in each crate's `Cargo.toml` (an arrow means "is depended on by"):

```text
vg-core ──────> vg-sim ───────────────────────┐
   │                                          ├──> vg-eval ──> vg-studies ──┬──> vg-cli
   ├──────────> vg-perception ──┐             │                             │
   │                            ├─> vg-runtime┘                             └──> vg-server <── HTTP/JSON ── web/
   └──────────> vg-control ─────┘

Direct edges besides the chain above:
vg-core ──────────────────────────────────────> vg-runtime
vg-core, vg-perception, vg-control ───────────> vg-eval
vg-core, vg-control, vg-sim, vg-eval ─────────> vg-cli
vg-core, vg-control, vg-sim, vg-perception, vg-eval ──> vg-server
vg-program ───────────────────────────────────> vg-cli, vg-server
vg-core, vg-sim, vg-perception, vg-control ───> vg-studies
vg-core, vg-sim, vg-control, vg-eval ─────────> vg-wasm ── wasm-bindgen ──> book/src/demos/ (browser)
```

| Crate | Direct workspace dependencies |
|---|---|
| `vg-core` | — |
| `vg-sim` | `vg-core` (+ upstream `calib-light-physics` via Git rev) |
| `vg-perception` | `vg-core` |
| `vg-control` | `vg-core` |
| `vg-runtime` | `vg-core`, `vg-perception`, `vg-control` |
| `vg-eval` | `vg-core`, `vg-sim`, `vg-perception`, `vg-control`, `vg-runtime` |
| `vg-studies` | `vg-core`, `vg-sim`, `vg-perception`, `vg-control`, `vg-eval` |
| `vg-program` | — |
| `vg-cli` | `vg-core`, `vg-control`, `vg-sim`, `vg-eval`, `vg-studies`, `vg-program` |
| `vg-server` | `vg-core`, `vg-control`, `vg-sim`, `vg-perception`, `vg-eval`, `vg-studies`, `vg-program` |
| `vg-wasm` | `vg-core`, `vg-sim`, `vg-control`, `vg-eval` |

### Crate purposes

| Crate | Purpose |
|---|---|
| `vg-core` | Frame conventions (`a_se3_b`), m ↔ mm `CalibrationBridge` (camera and laser plane), truth/assumed calibration newtypes, the labelled covariance of the calibration and robot errors and its effect on an observer (`calibration_covariance`, [ADR 0021](adr/0021-constant-calibration-error.md)), `FidelityTier`, observation envelopes, task covariance, deterministic RNG, nearest-rank / rounded-index percentiles (`stats`), the `ExperimentLog` schema (family-specific optional fields in `#[serde(flatten)]` extensions such as `LaserStepExt` / `LaserSummaryExt`, so the JSON stays flat; a new family appends its field or extension after the existing ones, as G7's `object_pose` and the per-stage wall time `TimingStepExt` / `TimingSummaryExt` do), the G7 workpiece model (`object_model`: `ObjectModel`, `WorkpieceAssetId`, tagged edge chains, symmetry; built-in `model.json` per asset), its identity and runtime resolver (`workpiece`: `WorkpieceRef`, `WorkpieceLibrary`) and the geometry-only depth raster `mesh_raster` shared by the renderer and the tracker's hidden-line test. |
| `vg-sim` | Cell files (`vg-cell/1`, `cell`) and the workcell simulated from one (backed by `etendue`), kinematic actuator with limits, servo lag, command delay and hidden joint bias, moving-object disturbances, delayed/lossy observation queue with staged latency and burst drops, tier A observers, and tier B rasterisers: `Flat`, `Lit` (ADR 0012), and `Photometric` (ADR 0014, shared `calib-light-physics` SI radiometry, Conductor/Dielectric GGX BRDF, Fresnel polarization, thin-lens DoF PSF, EMVA 1288 sensor readout, UR5e arm capsules), plus 3D surface laser stripe and the G7 mesh renderer (`mesh_render`: posed `ObjectModel` meshes on carrier platforms in the lit cell, exact sub-sample silhouettes under distortion; `Lit` or `Photometric` shading, the latter with the shared `calib-light-physics` radiometry per panel source, per-light shadow maps for self- and object-to-object shadows, thin-lens PSF and a per-row-stream EMVA 1288 readout that does not depend on the thread count, ADR 0014 addendum; optional robot occluders `mesh_occluders`: UR5e capsules and a held box, occluding and casting shadows, opt-in). |
| `vg-perception` | Classical perception composed over `vision-metrology`: LSD-like line and unknown-contour extraction, local eye-in-hand `EdgeTracker` with glare detection and calibrated ray-plane `TaskCovariance2D` (`1/N` scaling, `table_z_sigma_mm` bias separated), three-tier re-acquisition (`reacquire`), coarse-prior providers and refinement (`prior`; classical Otsu, shape-select Otsu, frozen-file replay — no learned model or truth-fed simulator), laser-stripe seam tracking (`laser3d`). |
| `vg-control` | Damped-least-squares Jacobian velocity resolver, the guidance-law interface with look-then-move, PBVS, IBVS and hybrid 2.5D (`guidance`, `pbvs`, `ibvs`, `hybrid25d`), static-target pose filter (`target_estimator`), contour follower with curvature feedforward (`contour`), 2-state linear workpiece-velocity Kalman filter (`estimator`: `EdgeStateEstimator`, horizon tied to `max_stale_s`), opt-in governors (`governor`: `BoundMpcGovernor` corridor speed governor with anti-windup integral for the contour follower, `FovReferenceGovernor` field-of-view reference governor for pose reach; both `enabled: false` by default), SE(3) constant-velocity error-state filter with NIS gate and symmetry unwrap (`se3_filter`), the G7 object follower (`object_follow`: PBVS on the predicted goal plus velocity feedforward, coast/hold/stop, FOV governor on projected model points), 6-DOF surface/seam controller (`surface3d`; a seam above `max_pos_sigma_mm` counts as not seen in every phase), resettable `Hold` → `Stopped` safety monitor with staleness hysteresis, which judges every outgoing command (`safety`). |
| `vg-runtime` | The online part of a task, without input or output, for any program that has images and robot states ([ADR 0023](adr/0023-session-api-without-io.md)). Shared by the tasks: `JointHistory` (the arm at the time of an exposure), `NewestObservation`, `RobotState`, `GuideCommand`. Contour following: `ContourPerceiver`, `ContourSearch`, `ContourGuide` and the path from the fixed camera (`find_contour`, `PlannedPath`). The other tasks still run in `vg-eval`. |
| `vg-eval` | Deterministic scenario runners (analytical, image, laser, pose reach) as `LoopMode`s over one shared loop core (`sim_loop.rs`: `LoopKernel`, `run_loop`, `StepRecord`/`ExperimentLog` assembly, RNG-order contract, [ADR 0015](adr/0015-simulation-loop-core.md)) selected by `runner_kind` from the `task` and the `fidelity` of the configuration, never from its name, truth-perturbed simulation prior (`PerturbedMaskPriorProvider`) and its frozen fixture generator (`generate_frozen_prior_assets`, used by the E2/E6 presets), scenario catalog and metadata, independent metric evaluation (per-frame NEES/coverage with Wilson 95% bounds, `hold_fraction`) and gates, scenario categories (`Showcase` for the Studio, `Regression` for the regression set), performance-regression set against a committed baseline (`regression.rs`, `crates/vg-eval/regression/baseline.json`), E2 contour suite, coarse-prior ablation, latency sweeps, Wilson intervals, PNG replay-dataset ingestion (`load_gray_png` / `save_gray_png`), passive frame sink (`RunOptions { frame_sink }`). Every runner takes a `vg_sim::Cell`. Entry points: `run_scenario` (built-in cell) / `run_scenario_with`, `run_pose_reach` / `run_pose_reach_with`, `run_laser_scenario` / `run_laser_scenario_with`; the crate root re-exports only `vg-eval`'s own items. |
| `vg-studies` | Research studies over the `vg-eval` runners: learned-prior study (`learned_study`), tier C Blender export (`blender_export`), multi-seed benchmark (`benchmark`), paired statistical studies (`studies`, `vg-cli study`), the G7 cold-start and scene-understanding studies (`object_follow_study`, `scene_study`), G7 with real timing and robot errors (`g7_realistic`), the G8 static-camera study (`static_camera_study`), the check of the reported pose covariance (`nees_gate`, ADR 0021) and the evaluation of real robot images (`real_robot`). Uses only the public `vg-eval` API. The regression set stays in `vg-eval`: it uses neither the benchmark nor the studies. |
| `vg-program` | Version and commit of the running program (`PROGRAM`), which its `build.rs` asks git for. It is compiled again with every commit, so only the two programs may depend on it. |
| `vg-cli` | Headless CLI over `vg-eval` and `vg-studies` for scripted and agent-driven runs (`regress`, `study`, `--estimator`, `bench`, `sweep`, etc.); reference in [`crates/vg-cli/README.md`](../../crates/vg-cli/README.md). |
| `vg-wasm` | WebAssembly bindings for the book's live demos (ADR 0011). |
| `vg-server` | Axum HTTP/JSON API over `vg-eval` and `vg-studies` (and `vg-sim` for frame re-rendering): scenarios (showcases by default, `?include=regression` for all presets), the JSON Schema of a `ScenarioConfig` (`/api/scenario-schema`), run, compare, sweep, pose-reach law comparison and Monte Carlo, per-step frames, robot mesh assets, Vision Lab learned-study inspection & closed-loop handoff, plus optional `--ml-url` HTTP proxy to `vg-ml-server`; optionally hosts the built SPA and preloads a saved log. No accounts: requests must come from and be addressed to loopback, `--host` or `--allow-host`; a configuration may only name JSON files under `assets/`; simulations are admitted through one bounded gate (`guard.rs`). |
| `web/` | Guidance Studio: React + `@vitavision/*` workbench (`Studio \| Vision Lab \| Editor \| Compare \| Trials \| Sweep`) that replays runs computed by `vg-server` and inspects frozen/live ML proposals. Holds no simulation or perception logic. |
| `ml/` | Optional `uv`-managed Python sidecar for region priors. Runs real models offline (SAM 3, SAM 2.1, DINOv3, PE-Core; optional `learned` extra) to write frozen prior files (ADR 0010), and also serves `vg-ml-server` (`GET /health`, `POST /propose`) for interactive Vision Lab use; the default install has only a NumPy threshold backend. Not needed to build or test the Rust workspace. |

`vg-server` depends on `vg-sim` directly (not only through `vg-eval`): it re-renders frames with `vg_sim::{render_planar_image, render_laser_stripe_image_with_hazards, RayCache}` when no captured tracker frame exists, uses `Workcell`, `PlanarShape` and `Surface3D` to build the scene geometry it sends to the Studio, and builds arm occluders with `vg_sim::arm_capsules_for`. Request fields become a `vg_eval::ScenarioOverrides` (see below); the server does not edit a `ScenarioConfig` itself. It names `vg-control` types (`GuidanceLawKind`) and `vg-perception` types (`PriorProposal`, `TaskPrompt` for the ML proxy) from their own crates: `vg-eval` re-exports none of another crate's items.

Notice the strict separation:
- `vg-perception` and `vg-control` **never** depend on `vg-sim`. They consume `ObservationEnvelope<T>` and `AssumedCalibration` from `vg-core` only.
- `vg-runtime` **never** depends on `vg-sim` or `vg-eval`, which its test `tests/dependencies.rs` checks. The simulated contour run (`vg-eval/src/contour_host.rs`) and the replay of a data set are two hosts of it, like a user's program.
- `vg-eval` orchestrates `vg-sim`, `vg-perception`, `vg-control` and `vg-runtime`, logging both `TrueCalibration`/true poses (for independent evaluation only) and controller inputs.
- `vg-cli` is a thin shell over `vg-eval` and `vg-studies`. `vg-studies` reaches `vg-eval` only through its public API (no `pub(crate)` access). `vg-server` runs scenarios through `vg-eval` and additionally uses `vg-sim` for frame re-rendering. The React Studio in `web/` is strictly a visual consumer and replay UI.
- **Learned models run in the optional Python sidecar only** ([ADR 0010](adr/0010-offline-learned-prior-protocol.md)). In benchmark studies, the `uv`-managed sidecar (`ml/`, optional `learned` extra) runs real models (SAM 2.1, SAM 3, DINOv3) offline on PNG images written by `vg-cli learned-scenes` and writes frozen `PriorProposal` files plus a provenance manifest under `assets/priors/learned/`; Rust replays them (`JsonFilePriorProvider`, `vg_studies::learned_study`), refines them classically, and scores them. For interactive exploration in Guidance Studio (`Vision Lab`), `vg-server` can optionally proxy single-frame grayscale images and operator prompts (`--ml-url`, default `http://127.0.0.1:8765`) to a locally running `vg-ml-server`, refine the live proposal classically, and launch closed-loop guidance via `ExternalPriorMode::InlinePrior`. No Rust crate depends on Python, torch or ONNX, and CI loads no model. The sidecar sees an image and an operator-style prompt, never pose, shape or calibration. The older files `assets/priors/e2_textured_prior.json` and `e6_variant_prior.json` remain a truth-perturbed simulation written by `vg-eval` (`provider = "truth_perturbed_sim"`).
- `vg-wasm` is the WebAssembly boundary of the book's live demos ([ADR 0011](adr/0011-wasm-demo-boundary.md)). It is a leaf: it exposes `run_pose_reach_analytical` (tier A) and the DLS resolver along a joint sweep through a typed JS API and implements no control, kinematics or simulation of its own. The demos in `book/src/demos/` only draw its results. A native-vs-wasm parity check (`book/check-demo-parity.sh`) runs in the `book` CI job.
- `vg_eval::PerturbedMaskPriorProvider` lives in `vg-eval`, so `vg-perception` contains no truth-fed simulation component. `vg-eval` projects a truth polygon into the image and degrades it before passing the noisy prior into classical refinement; its `confidence` is derived from the realized perturbation RMS.

## Module layouts: scenarios, server, CLI

**`vg-eval/src/scenarios/`** holds the scenario catalog, one static registry.

| File | Holds |
|---|---|
| `id.rs` | `ScenarioId` (with serde aliases and `LEGACY_SLUGS`), `ScenarioFamily` (E0–E6, G1, G7, G8), `ScenarioCategory`; `slug`, `family`, `category` and `from_slug` read the registry. |
| `registry.rs` | `pub static SCENARIOS: &[ScenarioSpec]`, one entry per scenario in catalog order: `{ id, slug, family, category, title, description, goal, extra_criteria, preset: fn() -> ScenarioConfig }`. `ScenarioId::spec()` is a `const fn` lookup. |
| `config.rs` | `ScenarioConfig` and its sub-configs (`SeamKind`, `LaserRunConfig`, `AcceptanceGate`, `ShapePreset`, `ControllerMode`, `ExternalPriorMode`). `ScenarioConfig::preset(id)` calls the registry entry's constructor. |
| `read.rs` | `ReadConfig`: the one way in for files, requests and saved logs, also behind `Deserialize` of `ScenarioConfig`. Two older forms have the settings of all tasks beside each other: that of version 0.2.0 without a `task`, and a later one with the word for it. Both become the configuration that gives the same run. The list `older_settings!` has every setting that moved, with its place now. `notes` names the settings that such a run never read and that are not at a usual value (`usual_values.json`), and a replaced `external_prior_mode`; `vg-cli run` and `replay` print them, and the server sends them as `left_out`. A problem in a block names its line and column, which the derived reader of a tagged enum loses. |
| `task.rs` | `Task`: the tagged block with the settings that only this task has, `TaskKind`: the word for it, and the accessors `ScenarioConfig::planar`, `object_follow` and so on, which give `None` for another task. What only one or two tasks have stands in their blocks, also `fidelity` and `controller`. What every runner has a place for stands beside them: timing, motion, the errors of calibration and arm, `render`, the stereo pairs and the gate. |
| `presets/{e0,e1,e2,e3,e4,e5,e6,g1,g7,g8}.rs` | One constructor per scenario, plus the family helpers (`presets/mod.rs::base` is the shared E0 base). |
| `validate.rs` | `ScenarioConfig::validate`, the only bounds check for presets, editor files, CLI configs and request overrides. A `ConfigError` has the `path` of the setting at fault (empty for a rule between settings) and the `text` that the CLI prints and the Studio shows. |
| `title.rs` | `custom_title`, the user's name for a scenario: at most 80 characters in one line, at least one of them visible. `validate` refuses another one. `/api/preview-scene` and `/api/change-task`, which the Editor sends while the user types, keep the text as it is; every other way in replaces it and has a note (`ReadConfig::written_title`). |
| `search_limits.rs` | Limits on the work of one search for a part, called by `validate`: at most 1,000,000 positions (places times turns), and limits on the turns, on the poses that are refined and on the passes of the tracker. The area of a survey depends on the wrist camera of the cell, so `scenario_workcell` checks its positions. |
| `unread.rs` | The part of `ScenarioConfig::notes` about settings that have another value than the default and that this run does not read, such as `render` in a run without images. `vg-cli run` prints the notes. `tests/settings_effect.rs` tries every setting of the schema in a run of each task and fails for one that changes nothing and is neither refused nor named, and for one that changes the run although a note says it has no effect; its lists hold the exceptions with their reasons. |
| `content.rs` | `ScenarioConfig::content_refs`: every file that a configuration names (local workpieces, frozen priors and proposals). `run_files.rs` reads them once per run, puts their hashes into `ExperimentLog.files` and compares a saved log with the files that are here (`doubtful_files`). |
| `schema.rs` | `scenario_schema`: the JSON Schema of a `ScenarioConfig`, behind the feature `schema` that `vg-server` and `vg-cli` switch on. The first paragraph of a field's comment is the explanation that the Studio shows, and a unit in a field's name becomes `x-unit`. Only the limits of the number types; `validate` states the others. The groups of the form and what a kind of run does not read are in `web/src/lib/allSettings.ts`. |
| `unknown.rs` | `unknown_fields`: the fields of a configuration that this version does not know. `refuse_unknown_fields` (feature `schema`) makes one `ConfigError` of each, at most 20, with the setting that may be meant, and refuses a configuration that it cannot check. `vg-cli run --config` and every request of `vg-server` with a `config` go through it: `/api/run-config`, `/api/preview-scene`, `/api/read-config` and `/api/live`. All four accept `ignore_unknown_fields: true`, which leaves the unknown fields out; the Editor sends it only to `/api/read-config`, when the user asks for it. A saved log is shown with a note instead, so `ScenarioConfig` itself accepts such fields. |
| `../task_change.rs` | `change_task`: a configuration in the Editor after the user has chosen another task, controller or fidelity (`TaskChange`). The new block is the one that the user had before (`KeptSettings`) or that of a preset, fitted to the tool of the cell. Not validated. |
| `overrides.rs` | `ScenarioOverrides`: the optional run-request knobs, `apply` (set fields, validate, then reject knobs of another family; the answer names what a changed controller took out because its task cannot have it) and `build(id)`. Used by `vg-server` (`RunRequest::overrides`), `vg-cli run` / `pose-reach-mc` / `compare` and `vg-wasm` (`PoseReachOptions::overrides`). |
| `catalog.rs` | `ScenarioDescriptor`, `list_scenarios` (iterates `SCENARIOS`), success criteria, scheduled events, pipeline stages, `guidance_law_catalog`. |

A new scenario is one `ScenarioId` variant, one `SCENARIOS` entry and one preset constructor (a new family gets a `presets/<family>.rs` and a `ScenarioFamily` variant). `tests/scenario_json_compat.rs` pins every preset's `ScenarioConfig` JSON and every descriptor JSON byte for byte. A new setting needs no entry in `tests/settings_effect.rs` if it changes a run of 0.2 s; the message of a failure says what is missing.

**`vg-server/src/`**: `lib.rs` holds the module table, the public re-exports, the public limits and `build_router`.

| File | Holds |
|---|---|
| `wire.rs` | Request and response types (the JSON wire shape), `RunRequest::overrides`. `tests/wire_contract.rs` checks the `RunResponse` shape against `web/src/types/api.ts` through generated fixtures (`web/src/types/__fixtures__/`, `VG_BLESS_WIRE=1` regenerates). |
| `error.rs` | `ApiError` (`error`, optional `validation_errors`: a list of `{path, text}`), its `From<OverrideError>`, and `ApiJson`, the body extractor that refuses malformed JSON with it. |
| `state.rs` | `AppState`, the LRU run store, cached runs and their frame cache. |
| `cells.rs` | The cells that a request can name: the built-in one and those of `--cell-dir`, checked once and kept under their hash. A run uses the kept cell and does not read the file again. |
| `glb.rs` | Checks a link mesh before a page gets it: size, complete file, no reference to another file or address. |
| `scene.rs` | Cell, stereo rig, link frames and workpiece geometry for the Studio; run responses; the `t = 0` scene preview. |
| `render.rs` | Per-step frame images (captured tracker input or re-render), PNG encoding, cell textures. |
| `routes/{runs,live,pose_reach,compare_sweep,learned,cells,workpieces}.rs` | The handlers, one module per API area. |

**`vg-cli/src/`**: `main.rs` holds `Cli`, the `Command` enum and dispatch. `cmd/<subcommand>.rs` holds each subcommand's `#[derive(Args)]` struct and `run`. `args.rs` holds the typed flag values (`clap::ValueEnum`s for controller, shading, stereo rig, estimator and split; value parsers for scenario, law, tier, study kind and tilt). `print.rs` prints run summaries.

**`vg-perception/src/`**: `segment.rs` is the one silhouette chain (Otsu → outer boundary loops → largest unclipped loop → RDP to a counter-clockwise curve) used by `external`, `part_pose`, `stereo`, `laser3d` and `prior`; `util.rs` holds the medians and the point-in-polygon test. `stereo/` is split into `pair` (triangulation and covariance), `pitch_check` (is one camera turned about the baseline), `matching` (epipolar curve matching and plane fits), `part_pose` (stereo part pose, contour acquisition, overhead seam) and `edge_tracker` (binocular tracking with single-eye fallback). `prior/` is split into `provider` (prompt, proposal, trait), `preprocess` (flattening, glare-capped Otsu, morphology), `classical` (Otsu, shape-select and outline-match providers) and `file` (frozen-file replay); `prior/mod.rs` keeps the refinement (`extract_contour_from_prior`, `lift_coarse_prior_only`). Percentile definitions live in `vg_core::stats`.

## Pose reach and guidance laws (G1)

One task, one law interface, one runner ([ADR 0009](adr/0009-pose-reach-and-guidance-law-interface.md)):

| Piece | Where | Role |
|---|---|---|
| `PoseReachTask`, `GuidanceLawKind`, `trait GuidanceLaw`, `build_guidance_law` | `vg-control/src/guidance.rs` | What the controller knows about the task (goal camera pose relative to the part, model points) and the swappable law axis. |
| `LookThenMoveController`, `PbvsController`, `IbvsController`, `Hybrid25dController` | `vg-control/src/{guidance,pbvs,ibvs,hybrid25d}.rs` | The four laws. All consume `ObservationEnvelope<PointSetObservation>` and reuse the DLS resolver and `SafetyMonitor`. |
| `TargetPoseFilter` | `vg-control/src/target_estimator.rs` | Optional static-target filter with delay compensation between the observation queue and the law. |
| `measure_part_pose`, `PartModel` | `vg-perception/src/part_pose.rs` | Tier B measurement: silhouette → metric contour on the assumed plane → registration to the nominal outline → pose and image features. |
| `PoseReachSpec`, `run_pose_reach`, `run_pose_reach_analytical`, `PoseReachReport`, `run_pose_reach_monte_carlo` | `vg-eval/src/pose_reach.rs` | The settings of the task `pose_reach`; seeded draw of part and start pose, the closed-loop run, truth-side scoring, and the Monte Carlo batch. |

The law is a field of the spec, not a scenario: the same scenario and seed give the same part pose and start configuration for every law. `run_scenario` dispatches to `run_pose_reach` for the task `pose_reach`.

## Cell file (`vg-cell/1`)

[ADR 0020](adr/0020-cell-file-and-task-type.md):

| Piece | Where | Role |
|---|---|---|
| `CellSpec` and its parts | `vg-sim/src/cell/mod.rs` | The document: an `etendue` `SceneSpec`, the role of its items, laser plane, uncertainties, arm capsules, appearance and sizes. Assumed values only. The book's page [The cell file](../../book/src/cell-file.md) explains every field, and a test compares it with the type. |
| `CellSpec::from_json`, `validate` | `vg-sim/src/cell/{mod,validate}.rs` | Reads the version first, rejects unknown fields at every depth and reports every broken rule with the path of its field, the value and the allowed range. |
| `Cell`, `Cell::load`, `Cell::built_in`, `Cell::built_in_with_name`, `Cell::id` | `vg-sim/src/cell/mod.rs` | A cell file joined with the robot it names (path relative to the file) and checked against it. The built-in cells, `assets/cells/ur5e-*.json`, are embedded by `cell/built_in.rs`, the one file that names its robot (`scripts/check_robot_names.py`). `Cell::id` is the name and content hash that every run log carries. |
| `CellFolder` | `vg-sim/src/cell/folder.rs` | The same for a server: opens files of one folder only, after following links, and takes a cell's name only from the list of files. |
| `Cell::assumed_calibration` | `vg-sim/src/cell/{mod,support}.rs` | The `CalibrationSet` for perception and control. Refuses a valid cell that the simulator cannot run yet, or whose value it would ignore, with the field's name (`SimError::UnsupportedCell`). |
| `Workcell::from_cell`, `CellDeviations` | `vg-sim/src/workcell.rs` | Derives the true calibration and the true scene from the cell. A hand-eye error moves the whole sensor head: the wrist camera and the rigs that carry wrist sensors. |
| `scenario_workcell` | `vg-eval/src/workcell.rs` | The workcell of a scenario in a cell, for the runners, studies and server: applies the scenario's deviations. |
| `ScenarioConfig::own_cell` | `vg-eval/src/workcell.rs` | The built-in cell that a scenario names, or the bench. Everything that runs or draws a scenario without another choice of the user takes this one; `every_preset_runs_in_the_cell_that_it_names_by_every_route` checks the server, and `every_command_runs_a_scenario_in_the_cell_that_it_names` the CLI. |
| `StatedCell` | `vg-eval/src/scenarios/older_cell.rs` | The camera or the laser that an older configuration states itself: which cell has it, or what to write into a cell file. |

The robot, its home position, arm capsules, pedestal and the links of the 3D view come from the cell and the robot's manifest. `vg-eval/tests/renamed_robot.rs` runs the built-in cell with other names for the robot, links, capsules, cameras, rigs and table, another link order and folder, and expects the same log hashes. `vg-eval/tests/cell_values.rs` tests that a run uses a value of the cell, refuses it, or names it as not used. `crates/vg-sim/tests/data/other-cell.json` is a cell in which every value that is read differs from the built-in one. Tests load it to show that each value reaches its place of use.

## Following a moving 3D workpiece (G7)

[ADR 0016](adr/0016-3d-object-model-tracking-and-following.md):

| Piece | Where | Role |
|---|---|---|
| `ObjectModel`, `WorkpieceAssetId`, `mesh_raster`, `ContourEdges`, `RenderMesh` | `vg-core/src/{object_model,mesh_raster,mesh_contour}.rs` | CAD knowledge without a pose: simplified mesh, materials, tracking edges with polarity, symmetry. Analytic models are generated by `scripts/build_workpiece_models.py` from each asset's `geometry.json`. Mesh-derived models come from `scripts/import_workpiece_mesh.py` (STL/GLB) and add `occluding_contours` (edge adjacency for view-dependent contours, `ContourEdges`, built once per model) and a finer smooth-shaded `render_mesh` for the simulator only (ADR 0016 addendum). |
| `WorkpieceRef`, `WorkpieceLibrary` | `vg-core/src/workpiece.rs` | Workpiece identity (built-in asset or local slug, serialized as the plain slug) and the explicitly passed resolver: built-ins plus an optional local, uncommitted directory of `<slug>/model.json` files, cached as `Arc<ObjectModel>`. Reaches G7 runs through `vg_eval::RunOptions::workpieces`; no filesystem on wasm (ADR 0016 addendum). |
| `ObjectMotion::Rigid6Dof`, `Motion6Dof`, `PlatformSpec`; `render_mesh_scene`; `RobotOccluders`, `robot_occluders` | `vg-sim/src/{disturbance,mesh_render,mesh_occluders}.rs` | Closed-form 6-DoF platform motion (validated against the tabletop) and the tier B mesh renderer (draws a model's `render_mesh` with interpolated normals when it has one; `MeshScene.robot` adds the cell's arm capsules and a held plate from the true kinematics, empty by default). Simulator only. |
| `track_object_pose`, `detect_object_pose`, `ObjectPoseObservation` | `vg-perception/src/object_pose/`, `vg-core/src/{types/observation,model_edges,mesh_contour}.rs` | RAPID-style edge tracker (IRLS on SE(3), calibrated 6×6 covariance, a `Matrix6` in memory as in the filter, or `None` and a `Lost` track when the edges do not fix the pose) and oriented-chamfer cold-start detector with polarity-aware verification and an `Ambiguous` outcome. They match crease chains, rims and, for mesh-derived models, the occluding contours of the tracker mesh seen near grazing. Both take `&AssumedCalibration` and use its eye-in-hand camera; the `*_in` variants (`track_object_pose_in`, `detect_object_pose_in`, `search_object_hypotheses_in`, `refine_and_verify_object_pose_in`, `appearance_signature_in`) take the assumed `CameraCalibration` of any camera (wrist or static), and the plain functions wrap them. |
| `Se3CvFilter`, `ObjectFollowController` | `vg-control/src/{se3_filter,object_follow}.rs` | Fuse, predict to now, and follow `T̂·S_k*·object_se3_cam_goal` with feedforward. The controlled frame is the eye-in-hand mount unless `ObjectFollowTask.tool0_se3_controlled` is `Some` (`cartesian_pose_error_frame`; the wrist FOV governor is then off). |
| `ObjectFollowSpec`, `run_object_follow`, `ObjectFollowReport` | `vg-eval/src/object_follow/` | `ObjectFollowMode` on the loop core, truth-side scoring at the workpiece, gates. The settings are the block `task` of kind `part_following`, which selects `RunnerKind::ObjectFollow`. Per step it logs `StepRecord.object_pose` (`ObjectPoseStep`, filter update as `vg_core::ObjectPoseUpdate`; on detection steps `detect: ObjectDetectEvidence`, the top hypotheses and the ambiguity margin, with their outlines on the overlay as `candidate_<rank>`). |
| `RunResponse.{object_asset, object_follow}`, `GET /api/workpieces/{asset}/model.glb` | `vg-server` | The Studio draws the full-resolution GLB at the true pose and the tracking edges at the estimate. |
| `ScenarioDescriptor.task`, `RunResponse.{description, config}` | `vg-eval`, `vg-server` | The Studio decides what a scenario or a run is by its `task`, never by its name. `description` has the tags and the pipeline of the run as it was made; `config` is there only for a log of an older form, as this version reads it. |
| `POST /api/change-task`, `notes` of a run, `/api/preview-scene` and `/api/read-config` | `vg-eval`, `vg-server` | The page asks for another task, controller or fidelity, sends back what was kept, and shows `ScenarioConfig::notes`. It makes no block of settings itself. |
| `settings` and `with_controller` of `GET /api/scenarios` | `vg-server` | The settings that a run request of the Studio can have, for the scenario and for each controller. The page leaves out what they give as `null`. |

### Live runs (ADR 0005 addendum)

| Piece | Where | Role |
|---|---|---|
| `ContourPerceiver`, `ContourSearch`, `ContourUpdate`, `ContourNotice` | `vg-runtime/src/contour/{perceiver,update}.rs` | From an image, its time stamp and the assumed camera pose to an `ObservationEnvelope`. The perceiver owns the stored contour, the place on it, the trackers, the recovery and the check of a proposal. What it notices travels in the update. `ContourSearch` is the slow search in the image of the fixed camera and can have a thread of its own. |
| `ContourGuide`, `GuideCommand` | `vg-runtime/src/contour/guide.rs`, `vg-runtime/src/robot.rs` | From robot states and updates to commands that are valid for a stated time. Gives the camera pose at an exposure. Without a current robot state, or after a fault of a clock, it holds and then stops. |
| `ContourHost` | `vg-eval/src/contour_host.rs` | Passes the calls of a simulated run to these objects, with the simulated delay between them. Its test module records the calls of three runs and gives them to fresh objects. |
| `StepSink`, `RunOptions::step_sink`, `RunCancelled` | `vg-eval/src/{frame_sink,sim_loop}.rs` | The shared loop kernel calls the sink after each assembled step with the `StepRecord` and, when the step captured one, the tracker-input image; `ControlFlow::Break` ends the run with `RunCancelled`. Passive: shared references only, its time excluded from the logged wall times, and no sink means byte-identical output. Every runner family passes it through `run_loop`. |
| `POST /api/live`, `GET /api/live/{id}/events`, `DELETE /api/live/{id}`, `GET /api/runs/{id}` | `vg-server/src/routes/{live,runs}.rs` | Register a run (the body of `/api/run` or `/api/run-config`), stream it as Server-Sent Events (`start`, `step`, `frame`, `done`, `run_error`) from a blocking thread, cancel it, fetch the cached run. Emission is paced to simulated time; the real-time factor, lag and over-budget flag are measured wall time and never feed the simulation. A dropped connection or `DELETE` cancels through the sink; at most two live runs; G1 refused. The compression layer skips `text/event-stream`. |
| `liveRun.ts`, `LiveBudgetBar` | `web/src/{lib,components}` | Pure reducer of the events (counts, worst step, budget bar) and the one-row readout; the store only appends what the server streamed (no simulation logic in the page). |

### Scene understanding before metric tracking (G7, ADR 0017)

[ADR 0017](adr/0017-scene-understanding-before-metric-tracking.md): Survey → Understand → Detect → Track → Follow.

| Piece | Where | Role |
|---|---|---|
| `ObjectProposal`, `ProposalRecord`, `ProposalVerdict`, `SceneUnderstandingRecord`, `UnderstandOutcome` | `vg-core/src/proposal.rs` | A region proposal with provenance (no pose) and the survey step's record (`ObjectPoseStep.scene`). |
| `search_object_hypotheses`, `refine_and_verify_object_pose`, `detect_object_pose_in_proposal`; `understand_with_proposals`, `understand_without_proposals` | `vg-perception/src/{object_pose,scene_understanding}.rs` | The detector split into search and refine/verify (`detect_object_pose` is their composition, bit-identical); proposals only restrict the search or exclude by label, verification decides. `&AssumedCalibration` only. |
| `SceneSpec`, `ProposalSource`, `object_scene_layout`, `understand_survey_frame`, `SceneProposalFile`, `write_survey_scenes` | `vg-eval/src/object_scene.rs` | Seeded cluttered layout (truth, simulation side), survey pose and hint, the simulated / frozen proposal sources, the modelled understand latency, truth-side scoring and the truth-free survey export. `ObjectFollowMode` runs the survey step when `ObjectFollowSpec.scene` is set. |
| `run_scene_study` | `vg-studies/src/scene_study.rs` | Paired study of every proposal source on the same survey frames (`vg-cli g7-scene-study`). |
| `ObjectAssetWire.extra_instances` | `vg-server` | Distractor instances (asset, scale, finish, world pose) for the 3D view. |

### Static-camera guidance (G8, ADR 0018)

[ADR 0018](adr/0018-static-camera-guidance-and-predicted-occlusion.md): a static (eye-to-hand) camera measures the part, the tool is guided to it, the robot hides it. Same `ObjectFollowMode` as G7; `ObjectFollowSpec.static_camera` selects the camera branch.

| Piece | Where | Role |
|---|---|---|
| `Occluders`, `OccluderCapsule`, `OccluderBox`, `LINE_OF_SIGHT_END_CLEARANCE_M` | `vg-core/src/occluder.rs` | Capsules and oriented boxes with a dilated line-of-sight test (one end clearance for the tracker, the detector and the scoring); perception's view of the robot, free of the simulator. |
| `CameraProjection`, `visible_model_edge_samples`, `ContourEdges::segments_seen_from` | `vg-core/src/{projection,model_edges,mesh_contour}.rs` | Pure geometry of the model-edge samples (projection, self-occlusion raster, occluding contours). The tracker calls it with the assumed camera and its estimate; the evaluator calls it with the true camera and the true pose to score occlusion, so truth never passes through `vg-perception` (the no-truth-leakage rule of `AGENTS.md`: the scoring calls no perception function). |
| `StaticViewStep` | `vg-core/src/types/log.rs` (`ObjectPoseStep.static_view`) | Per step: captured, visible fraction, masked count, blind and reason, the true hidden fraction (scoring only), tool goal and tool error. |
| `CalibrationMismatch.ext_*` | `vg-sim` | Eye-to-hand error of the cell's external camera, which is the static camera. |
| `ExternalCameraOverride`, `Cell::with_external_camera` | `vg-sim` | Another external camera in a cell, to draw a log whose scenario stated its own. |
| `OcclusionMask`, `track_object_pose_masked_in`, `detect_object_pose_masked_in`, `for_image_scale`, `detect_hidden_lines`, `covariance_about_object_origin`, `occluder_outlines_px` | `vg-perception/src/object_pose/` | Masked tracking (masked samples neither matched nor missed; `occluded` → `Lost`), masked cold (re-)search (chamfer search over an occluder depth map, masked refinement and verification), thresholds scaled to the image, hidden lines in the detector, the observation-contract covariance. |
| `StaticCameraSpec`, `predicted_occluders`, `true_occluders`, `true_edge_samples`, `score_occlusion`, `OcclusionScore`, `object_frame_error`, `StaticGuideReport` | `vg-eval/src/static_camera.rs` | Tool, held plate and search spec; the robot predicted from **encoder** joints and the **assumed** camera pose; truth-side scoring (object frame error with tilt / yaw split and NEES with and without the declared systematic term, final tool error, blind fraction by the tracker and by truth, hidden-at-end on truth, the mask against the true robot: recall and false-mask fraction). |
| `run_static_camera_study` | `vg-studies/src/static_camera_study.rs` | The pre-registered N = 50 study (`vg-cli g8-study`). |

## Learned-prior study

| Piece | Where | Role |
|---|---|---|
| `l1_scenes`, `write_l1_scenes`, `L1ScenesIndex` | `vg-studies/src/learned_study.rs` | Seeded tier B scene family (clutter, low contrast, glare, plus the E2 cluttered frame), development / held-out split, PNG export and the truth-free `scenes.json`. |
| `vg_ml.learned`, `vg_ml.study` (`vg-ml-export-study`) | `ml/` | Real models behind the `learned` extra; export of frozen priors and `manifest.json`. Offline only. |
| `LearnedPriorManifest`, `run_l1_study`, `l1_gate` | `vg-studies/src/learned_study.rs` | Replay of the frozen files, image-fingerprint check, common classical refinement, truth-side scoring and the pre-registered gate. |
| `ShapeSelectOtsuProvider`, `ShapeDescriptor`, `flatten_illumination`, `ClassicalOtsuProvider::{strict_hint, flatten}` | `vg-perception/src/prior/{preprocess,classical}.rs` | Classical baselines the learned methods are compared with: illumination flattening, threshold, and component selection by taught shape descriptor or by click. |

Ground truth enters this study only inside `vg-studies` / `vg-eval`: scene generation (including the simulated operator click) and scoring.

## Cell appearance and what the Studio draws (ADR 0012)

- **One cell, two views.** `vg_sim::CellAppearance` (panel light, ambient, table and part materials) and the sizes of table, floor and pedestal in the cell file define the cell. `Workcell::render_context()` builds the `CellRenderContext` the tier B renderer shades with, lazily, from the true table pose. The server sends the same description to the Studio (`RunResponse.cell`) and serves the albedo rasters the renderer samples (`/api/cells/{name}/{content_hash}/textures/{table,part}.png`, 128 = mean albedo, row 0 = `+Y` edge), so the 3D view and the camera image show one cell.
- **Geometry contract.** The work plane, table-frame `z = 0`, is the part's **top face**; perception's plane is unchanged. The tabletop is at `z = −thickness`.
- **Outlines.** `PlanarShape::outline_mm` gives exact part outlines (outer loop counter-clockwise, holes clockwise) built from lines and arcs; `sample_true_boundary_mm` resamples them (Kidney, Bar and Plate use their own samplers). The Studio extrudes them (`RunResponse.workpiece`).
- **What the Studio may show.** Truth poses and outlines for display, and the planned path that perception handed the controller (`ExperimentLog.planned_path_world_m`, assumed calibration). In `Shading::Lit` / `Flat`, the robot casts no shadow in the 3D view because those modes render no arm; under `Shading::Photometric` (ADR 0014), `vg-sim` renders physical UR5e arm link capsules for cast shadows and external camera occlusion. For offline path-traced tier C, `vg-cli export-blender` exports `blender_scene.json` plus matched `tier_b_lit/` and `tier_b_photometric/` datasets, and `scripts/render_tier_c_blender.py` renders Cycles PNGs (`assets/datasets/e4_tier_c_cycles/`), verified deterministically in CI by `crates/vg-studies/tests/tier_c_replay.rs` without requiring Blender.
- **Studio state.** Run state lives in `useGuidanceStore`; view preferences (guides, inset fold and corner) in `useViewStore`, persisted in `localStorage`. Presentation mode (`?present=1`) never writes those preferences.

## Numbered Invariants

1. **Transform naming (`a_se3_b`)**: Every `Isometry3<f64>` maps coordinates from frame `b` into frame `a` (`p_a = a_se3_b * p_b`), matching `etendue` and `calibration-rs` ADR 0009.
2. **Coordinate frame conventions**:
   - World frame: right-handed, `+Z` up, SI metres.
   - Camera frame: OpenCV (`+Z` forward along optical axis, `+X` right, `+Y` down).
   - Planar target / worktable frame: `z = 0` plane with outward normal along `+Z`.
   - Pixel centres: `PixelCentre::Integer` (pixel `i` centered at coordinate `i`, image spans `[-0.5, W - 0.5] × [-0.5, H - 0.5]`), matching `etendue-synth` and `vision-metrology`.
3. **SI metres vs metrology millimetres**: `vg-core`, `vg-sim`, `vg-control`, and `vg-eval` store poses in metres (`f64`). `vision-metrology::metric` uses millimetres (`f32` storage, `f64` accumulation). All conversions pass through `vg_core::bridge`.
4. **Explicit calibration & camera-model compatibility**: `vg_core::bridge` converts `CameraParams` (`Pinhole`, `None` or `BrownConrady5`, `Identity` sensor) to `vision_metrology::metric::CameraModel` and returns an explicit `CoreError::UnsupportedCameraModel` for Scheimpflug sensor tilt or unsupported models rather than silently discarding parameters.
5. **Type-level truth isolation**: `TrueCalibration` and `AssumedCalibration` are distinct newtypes wrapping `CalibrationSet`. Perception and control APIs only accept `&AssumedCalibration`. Exception: the stereo helpers in `vg_perception::stereo` take a `&StereoRigCalibration`, which callers borrow from the assumed calibration (`wrist_stereo()` / `external_stereo()`). Every camera, the table and the laser plane is optional in a `CalibrationSet`: an accessor returns it or `MissingRole`, perception and control pass that error on, and only the simulated `Workcell` demands both cameras and the table, once, when it is built.
6. **Exposure-time pose association**: Every observation carries `capture_time_s`, `arrival_time_s`, `frame_id`, `assumed_world_se3_camera_at_capture`, `quality`, and `ObservationStatus`. Controllers associate pixel measurements with the camera pose at `capture_time_s`, never `arrival_time_s`.
7. **Simulated vs wall-clock time**: `sim_time_s` advances deterministically in fixed simulation ticks (`dt`), while `wall_step_ms` / `total_wall_ms` measure host execution time independently. Per-stage wall time (`StepRecord.stage_wall_ms`, `RunSummary.stage_wall_p50_ms` / `_p95_ms`) is logged only, absent on wasm, and never read by simulation or control; golden-hash and wire-contract scrubs remove its keys.
8. **Deterministic seeded RNG**: All noise, dropouts, and initial perturbations use `vg_core::DeterministicRng` (`ChaCha8Rng`), never OS entropy. JSON round-trips use `serde_json`'s `float_roundtrip`.
9. **Explicit failure observability & conservative safety**: Missing, delayed, stale, out-of-view, or ambiguous observations are represented explicitly in `ObservationStatus`; controllers enter `Hold` (zero velocity) on stale/lost frames and when no motion follows from a good one, and latch `Stopped` when the time on hold, less the time in motion on a current view since, reaches a limit, whatever the reason of the hold, rather than hallucinating motion. This policy is not a safety function: a real robot needs the limits, watchdogs and interlocks of its own controller, validated independently.
10. **Docs move with code**: rule 6 of [`AGENTS.md`](../../AGENTS.md#mandatory-invariants) says which file changes when.

## ADR Index

- [ADR 0001](adr/0001-workspace-and-upstream-pins.md): Workspace structure, upstream Git pins, and `nalgebra`/`vision-calibration-core` unification. `Cargo.lock` is committed and CI builds with `--locked`.
- [ADR 0002](adr/0002-closed-loop-simulation-and-truth-isolation.md): Incremental simulation architecture, observation envelopes, and truth isolation.
- [ADR 0003](adr/0003-visual-control-and-safety-policy.md): Visual servoing formulations (PBVS, IBVS, contour follower), Jacobian damping, and `Hold`/`Stopped` safety policy.
- [ADR 0004](adr/0004-fast-image-synthesis-and-metrology-pipeline.md): Tier B SDF image synthesis (`RayCache`) and `vg-perception` (`vision-metrology`) pipeline.
- [ADR 0005](adr/0005-replay-log-and-workbench-studio.md): Replay log API (`vg-server`) and `@vitavision/*` Guidance Studio (`web/`).
- [ADR 0006](adr/0006-perturbation-model-and-benchmark-metrics.md): Staged latency, actuator dynamics, tier B photometric hazards, and Monte Carlo benchmark metrics.
- [ADR 0007](adr/0007-replay-and-embedded-imx95-contract.md): PNG replay dataset manifest (an ingestion format for tier B/C/R images). The comparison with a log of an embedded device is removed; no device evidence exists.
- [ADR 0008](adr/0008-fidelity-vocabulary.md): The five evidence tiers (A analytical, B synthetic image, C physically rendered, R replayed real, L live hardware) and the rules for labelling evidence.
- [ADR 0009](adr/0009-pose-reach-and-guidance-law-interface.md): The pose-reach task (G1), the `GuidanceLaw` interface and its four laws, part-pose measurement by contour registration, the target pose filter, and the metric and Monte Carlo definitions.
- [ADR 0010](adr/0010-offline-learned-prior-protocol.md): Offline learned-prior protocol — what a model may see, frozen prior files and the provenance manifest, development / held-out discipline, determinism and credentials.
- [ADR 0011](adr/0011-wasm-demo-boundary.md): The WebAssembly boundary of the book's live demos: what `vg-wasm` exposes, the no-reimplementation rule, the two wasm-enabling changes to existing crates, and the native-vs-wasm parity test.
- [ADR 0012](adr/0012-lit-cell-sensor-model.md): The lit cell sensor model, the tier B default (amends ADR 0004): one cell appearance shared by the renderer and the Studio, the geometry contract (work plane = the part's top face, finite table, floor), the shading terms and their normalisation, the band limit on textures, and the flat model kept for the learned-prior study.
- [ADR 0013](adr/0013-calibrated-stereo-vision.md): Calibrated wrist (`80 mm` baseline) and ceiling (`240 mm` baseline) stereo rigs integrated across G1, G2, and G3 guidance using `etendue_scene::RigLayout`, distorted triangulation with 3×3 covariance propagation, a pitch check of the wrist pair, and glare-aware asymmetric eye fallback.
- [ADR 0014](adr/0014-shared-photometric-rendering.md): Shared photometric rendering (`Shading::Photometric`) backed by extracted `calib-light-physics` crate (SI radiometry, Fresnel polarization BRDF, DoF PSF, EMVA 1288 noise, UR5e arm occlusion and shadows).
- [ADR 0015](adr/0015-simulation-loop-core.md): One simulation loop core (`vg_eval::sim_loop`: `LoopKernel` + `LoopMode` hooks + `run_loop`) for the analytical, image, laser and pose-reach runners; the per-step RNG-order contract; one `StepRecord` / `ExperimentLog` builder; `runner_kind`; and the golden-log guard (`crates/vg-eval/tests/golden_logs.rs`).
- [ADR 0016](adr/0016-3d-object-model-tracking-and-following.md): 3D object model, tracking and following (G7): analytic simplified models of the real workpieces, the `ObjectPoseObservation` contract (6×6 left-perturbation covariance, track state), classical edge tracker and chamfer detector, SE(3) filter with feedforward follower, mesh rendering, scoring at the workpiece, tier B caveat.
- [ADR 0017](adr/0017-scene-understanding-before-metric-tracking.md): scene understanding before metric tracking: the Survey → Understand → Detect → Track → Follow contract, the `ObjectProposal` plug point (a proposal narrows the classical search, never becomes a pose), proposal sources (`none`, `simulated`, `frozen`), truth isolation of the cluttered layout, the frozen survey-frame protocol and the pre-registered gate.
- [ADR 0018](adr/0018-static-camera-guidance-and-predicted-occlusion.md): static-camera guidance (G8): eye-to-hand camera spec and calibration error, perception in the static camera with scaled thresholds and hidden lines, robot occlusion predicted from measured joints and assumed calibration, coasting while hidden, declared calibration uncertainty in the reported covariance, pre-registered N = 50 gates.
- [ADR 0019](adr/0019-real-robot-image-evaluation.md): real-robot image evaluation (tier R): importing a calibration with its joint covariance, the dataset format `vg-real-views/1`, the committed subset and the pre-registered gates.
- [ADR 0020](adr/0020-cell-file-and-task-type.md): a cell file for robot, cameras and table, and an explicit task type in the scenario.
- [ADR 0021](adr/0021-constant-calibration-error.md): a constant calibration error is reported beside the pose filter, with one covariance convention and a gate for it.
- [ADR 0022](adr/0022-tool-point.md): the cell file states the tool, and contour and seam runs steer and score its tip.
