# ADR 0015: One simulation loop core for every runner

Status: accepted (2026-12-08)

## Context

`vg-eval` had four closed-loop runners — the analytical E0 loop (`runner.rs`), the tier B
image loop (`image_runner.rs`, one ~970-line function), the E5 laser loop
(`laser_runner.rs`) and the G1 pose-reach loop (`pose_reach.rs`). Each copied the same
skeleton: start configuration by inverse kinematics, hidden joint bias, the stateful
actuator, the eye-in-hand camera timer, the delayed and lossy `ObservationQueue`, the
effective (stale) observation status, the actuator step, a hand-built 27-field
`StepRecord` and an `ExperimentLog` literal (five literals with the replay runner). A fix to
the shared part had to be made four times, the copies had started to drift (the scenario
catalog had its own runner classification that disagreed with `run_scenario` for G1), and a
new task (a camera following a moving 6-DoF object) would have needed a fifth copy.

The runners are seeded and must stay byte-reproducible: every log in `docs/dev/status.md`
is quoted with its seed.

## Decision

1. **`vg_eval::sim_loop`** (crate-private) holds the loop core:
   - `LoopKernel` owns the configuration and cell references, the seeded noise stream
     (`DeterministicRng`), encoder and true joint state (bias applied once in
     `LoopKernel::new`), `ActuatorState`, the eye-in-hand camera timer, the step count and
     the run stopwatch (`WallClock`, so every runner also works on wasm).
   - `trait LoopMode` is what a runner supplies: `true_world_se3_object`, `begin_step`
     (auxiliary sensors on their own timers), `capture_due` (default: the camera timer),
     `capture`, `deliver`, `control`, `score` (returns `StepExtras`) and `finish`
     (builds the outcome). `run_loop(kernel, mode, sink)` drives it.
   - `ObsChannel<T>` wraps an `ObservationQueue<T>`, which simulates the delay, and the
     `vg_runtime::NewestObservation<T>` that it fills, for any payload type. Modes own their
     channels, so a new mode brings its own observation type. `base_summary` / `lost_summary`
     build the observation summary; `solve_camera_ik` the start configuration.
   - `assemble_step_record(StepCommon, StepExtras)` is the only place a `StepRecord` is
     put together; `build_experiment_log` / `scenario_log` the only place an
     `ExperimentLog` is.
2. **Modes.** `AnalyticalMode`, `ImageMode` (acquisition, global relocalisation, false-proposal
   injection, stereo and mono tracking, truth scoring as named stages; it keeps its
   Tier-3 relocalisation channel and gate inside its hooks), `LaserMode` and
   `PoseReachMode`. The modes of contour, pose reach and laser seam are hosts of `vg-runtime`
   ([ADR 0023](0023-session-api-without-io.md)): they render, delay and score, and the crate
   measures and commands. The public `run_*` functions and their signatures are unchanged.
3. **RNG-order contract.** Per step, `run_loop` calls: resolve poses and the true object
   pose → `begin_step` → (if due) advance the timer, `capture` → `deliver` → `control` →
   `score` → actuator step → `StepRecord`. A mode draws from the kernel's RNG only where
   the runner it replaced drew, and keeps the floating-point expression order. Pre-loop
   draws (image acquisition, laser overhead localisation) stay before the first step.
4. **One runner classification.** `pub fn runner_kind(cfg) -> RunnerKind` (`PoseReach`,
   `Laser`, `Image`, `Analytical`) is used by `run_scenario` and by the scenario catalog.
5. **Golden-log guard.** `crates/vg-eval/tests/golden_logs.rs` (ignored by default; run
   with `--release --ignored`) hashes every preset's log (wall-clock fields zeroed, echoed
   config removed) plus the report of a G1, G7 or G8 run or the E5 diagnostics, per
   platform.
   `vg-cli regress --check` compares the same hashes (`vg_eval::golden`). Each preset has
   two: `motion` covers joints, commands, true poses, observations and detections, `rest` covers errors,
   uncertainties, summary and reports. A change of the scoring alone leaves `motion` as it is.
   A hash may change only in a commit that explains the change and re-measures the status
   numbers.

## Consequences

- The four ports changed no result: every preset hash is identical before and after.
- A new loop (e.g. an object-following mode with its own observation type and per-step
  extension) is one `LoopMode` implementation; the shared bookkeeping comes for free.
- The image runner's false-proposal times are a configuration field
  (`false_proposal_times_s`, default `[0.9, 1.8, 2.7]`).
- For G1 configurations the scenario catalog now lists the frame-drop windows (and, at
  tier B, the occlusion window) that the pose-reach observation queue applies; tags and
  fidelity notes are unchanged.
- Per-step state that crosses hooks (overlay, recovery event, laser profile) lives in the
  mode and is taken in `score`; a mode that forgets to take it would leak it into the next
  step, which the golden guard would catch for the presets.
- The replay runner (`replay_dataset.rs`) is not a closed loop and has no `LoopMode`. It calls
  the same perceiver and guide of `vg-runtime` as the image runner, and uses the shared
  `ExperimentLog` builder.
