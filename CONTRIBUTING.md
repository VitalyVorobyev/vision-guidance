# Contributing & Workflow Guide

## PR & Branch Workflow

All work lands on `main` via focused, reviewable pull requests merged one by one by rebase, so `main` stays linear and each commit stands alone:

1. Start from an up-to-date `main` branch (`git checkout main && git pull --ff-only`).
2. Create a descriptive branch (`feat/...`, `fix/...`, `docs/...`).
3. Implement scoped changes with regression tests.
4. Update long-term context docs in the same PR:
   - The matching file in [`docs/dev/results/`](docs/dev/results/) with measured metrics (fidelity tag, seed, N). Touch [`docs/dev/status.md`](docs/dev/status.md) only when the current state or a known limitation changes; it stays about one page and carries no change history.
   - [`docs/ROADMAP.md`](docs/ROADMAP.md) when a phase begins or ends.
   - The [issue](https://github.com/VitalyVorobyev/vision-guidance/issues) that the change finishes: close it with the pull request. Issues are the only list of open work. An ID such as H42 or F16 in a result or a decision record is the start of an issue's title: `gh issue list --state all --search "H42 in:title"`. Issues with the label `later` are closed because nobody plans them, not because they are solved. New questions that need an experiment or a design decision go to [`docs/OPEN-PROBLEMS.md`](docs/OPEN-PROBLEMS.md).
   - [`CHANGELOG.md`](CHANGELOG.md) under `[Unreleased]`.
   - [`docs/dev/system-design.md`](docs/dev/system-design.md) and a new ADR under [`docs/dev/adr/`](docs/dev/adr/) whenever crate boundaries, data schemas, or coordinate/control conventions change.
5. Run all quality gates locally and verify they pass cleanly.
6. Open the PR (`gh pr create`) and merge only when CI / local gates pass.

## Quality Gates

Every PR must pass the jobs of [`.github/workflows/ci.yml`](.github/workflows/ci.yml). Run the same commands locally before opening it: `python3 scripts/run_gates.py` runs all of them, some at the same time, keeps the logs in `target/gates/` and names the failed ones in its last line. `--list` shows its commands, and a name such as `clippy` runs only that gate. A pull request that changes documents only skips the Rust jobs (`rust-tests`, `regress`, `whole-study`); `scripts/ci_docs_only.py` lists what counts as a document, and any other path runs everything. The final job `rust` ("Rust check, clippy, test") passes only if each of the three succeeded or was skipped for that reason; branch protection requires it.

**Rust (job `rust-tests`)**

```bash
cargo fmt --all -- --check
cargo clippy --workspace --all-targets --locked -- -D warnings
cargo test --workspace --locked
```

CI runs the same tests with `cargo nextest run --workspace --locked` (tests of different binaries side by side, about half the time; `.config/nextest.toml`) and the documentation tests with `cargo test --doc`. `--locked` makes a stale `Cargo.lock` an error, as in CI. The job also fails if anything under `assets/privatepieces/` is tracked by git (local workpieces are never committed).

**Performance-regression set and whole-study tests (jobs `regress` and `whole-study`, release build, slow)**

```bash
cargo run --release --locked -p vg-cli -- regress --check --wall-factor 8
python3 scripts/fetch_robot.py abb_irb1200_5_90   # its files are not committed
cargo test --release --locked --workspace -- --ignored \
  --skip every_preset_reproduces_its_golden_log_hash --skip stereo_glare_win_rates \
  --skip every_preset_runs_the_same_with_the_renamed_arm \
  --skip a_preset_under_another_name_has_its_golden_log_hash \
  --skip every_preset_is_free_of_the_values_that_it_is_said_not_to_use \
  --skip no_whole_run_differs_in_a_turned_or_moved_cell \
  --skip a_setting_changes_the_run_or_somebody_says_why_not \
  --skip mesh_render::tests::timing --skip mesh_render::tests::photometric_timing \
  --skip mesh_render::tests::write_example_pngs
```

`regress --check` runs every preset once and the fixed-seed pose-reach Monte Carlo cases. It compares gates and metrics with `crates/vg-eval/regression/baseline.json` and the hash of every preset's log with `crates/vg-eval/tests/golden/log_hashes.json`. The CI job `regress` runs it in two shards (`--shard 1/2`, `--shard 2/2`), each case in exactly one of them.

The `--ignored` run holds the whole-study tests. The CI job `whole-study` runs it in two parts: the tests named in `LONG_TESTS` in `ci.yml`, and every other one; the second part also repeats the golden frame test of `vg-sim` in the release build. The ten skipped tests stay runnable locally: `every_preset_reproduces_its_golden_log_hash` (the hash comparison that `regress --check` already makes), `every_preset_runs_the_same_with_the_renamed_arm` (CI runs one preset for each code path; run all of them before a release), `a_preset_under_another_name_has_its_golden_log_hash` (CI compares the first 0.2 s of every preset under two other names; run this one before a release, too), `every_preset_is_free_of_the_values_that_it_is_said_not_to_use` (CI runs a short scenario of each kind for every number of the cell file; run this one before a release, too), `no_whole_run_differs_in_a_turned_or_moved_cell` (CI compares the start of every preset; run this one before a release, too), `a_setting_changes_the_run_or_somebody_says_why_not` (CI tries every setting in one short run of each task, without those in the list `LATER`; run this one after a change of that list and before a release), `stereo_glare_win_rates` (the multi-seed, print-only study in `seed_studies`), the mesh renderer's `timing` and `photometric_timing` (a wall-clock assertion on a shared runner is not a correctness gate) and `write_example_pngs` (writes example images). Run one with, for example, `cargo test --release -p vg-sim mesh_render::tests::timing -- --ignored --nocapture`.

**Re-blessing.** Only when a change is intended; explain it in the family's file in `docs/dev/results/`. `vg-cli regress --bless` rewrites the baseline and the golden hashes of the platform it runs on. Floating-point results differ between platforms, so the hash file is keyed by `<arch>-<os>` and has `aarch64-macos` and `x86_64-linux`. A change that moves a preset must update both, or CI fails:

- macOS: `regress --bless`, or only the hashes with `VG_BLESS=1 cargo test --release -p vg-eval --test golden_logs -- --ignored`.
- Linux: run the same there, or copy the values that the failed `regress` jobs print under "measured hashes" (each shard prints its own presets).

On any other platform the comparison fails; work there with `regress --check --skip-hashes`, which prints that no hash was checked. A new log field must be added to `MOTION_FIELDS` or `REST_FIELDS` in `crates/vg-eval/src/golden.rs`; until then every hash fails. `tests/regression_baseline.rs` lists the presets that fail their gate by design or because of a known defect; a baseline with any other failing case fails `cargo test`.

**Web Studio (job `web`)**, when `web/` changes:

```bash
cd web && bun install --frozen-lockfile && bun run typecheck && bun run test && bun run build
```

`bun run test:e2e` (a browser smoke test of the Studio) is not in CI; run it locally after Studio changes (it needs `cargo build --release -p vg-server`, `bun run build` and Playwright's Chromium).

`bun scripts/check-unread-settings.ts` in `web/`, with a release server running, changes every setting that the Editor hides and compares the steps of the runs. Run it after a change to what a runner reads.

**ML sidecar and Python scripts (job `ml`)**

```bash
uv run --project ml --locked --with pytest --with httpx pytest ml/tests
python3 scripts/check_docs.py                            # current facts, links, length
python3 scripts/check_robot_names.py                     # no code names the built-in robot
python3 scripts/build_workpiece_models.py --check        # tracking models are current
python3 -m unittest discover -s scripts -p 'test_*.py'   # mesh importer core, CI path rules
```

No model is downloaded and no credentials are needed.

**Book (job `book`; the Pages workflow builds the same way)**, when `book/`, `crates/vg-wasm` or a quoted number changes:

```bash
book/build-demos.sh            # WebAssembly demos (wasm32 target and wasm-pack)
book/check-demo-parity.sh      # wasm against the native runner (Node)
mdbook build book              # fails on broken links; needs mdbook-linkcheck
```

The pinned tool versions are in `.github/actions/book-tools/action.yml`.

Never commit `.DS_Store`, `target/`, `node_modules/`, or `runs/`.

## Hosted demo

<https://vitalyvorobyev.github.io/vision-guidance/demo/> is the Studio with five recorded runs, for visitors who install nothing. `.github/workflows/demo.yml` records them, plays them in a browser and passes them to the Pages workflow; nothing recorded is committed. The runs are `FEATURED` in `web/src/lib/scenarioBrowser.ts`, and the text above each is in `web/src/components/DemoBar.tsx`: check its numbers when a result changes.

```bash
cargo build --release -p vg-server
cd web && bun run build:demo && node scripts/check-demo.mjs   # needs cwebp, the robot meshes and Playwright's Chromium
```

A run may take at most 10 MiB to load.

## README Media

The chart and the clips in `docs/media/` are captured from the Studio's presentation mode (`/?present=1&scenario=…&shape=…&seed=…`). Regenerate them after a visible change to the cell, the renderer or the Studio:

```bash
cargo build --release -p vg-server
cd web && bun run build && bun run media          # add `-- --only g7,e4` or `-- --mp4`
```

The script starts its own server on port 8799, steps the playhead frame by frame (the output does not depend on timing), and encodes animated WebP with `img2webp`. It needs Playwright's Chromium (`bunx playwright install chromium`), ffmpeg, libwebp's `img2webp`, and the robot meshes (`scripts/fetch-robot-meshes.sh`). Each clip must stay under 3 MiB; MP4 copies for a release go to `target/media/` and are not committed. The README says that they are simulated. Look at every clip before you commit it.

## Releases

A tag `v<version>` runs [`release.yml`](.github/workflows/release.yml). It builds an archive with the server, the Studio and its data for Linux, Windows and macOS, tests each one on a machine without the sources, and publishes a GitHub Release. The text of the release is the section `## [<version>]` of `CHANGELOG.md`.

1. Set `version` in `Cargo.toml` and move the `[Unreleased]` entries into a section for the version. Merge it, and wait for green CI on that commit.
2. Dry run: `gh workflow run release.yml`. It publishes nothing; the archives are artifacts of the run. A pull request that changes the release files does this for Linux and Windows.
3. Tag that commit and push the tag. The workflow refuses a commit that is not on `main` or has no green CI run.

The release appears with the Linux and Windows archives. The macOS archive follows when its job ends. If that job got no runner, run the failed jobs again.

`scripts/release_package.py` lists the files under `assets/` that go into the archive. Add a file there when the server starts to read it, and use it in `scripts/release_smoke.py`. New data needs its licence in `scripts/release/data.md`.

## Experiment Reporting Protocol

Whenever reporting numerical results in `docs/dev/results/`, PR descriptions, or commit messages:

- State the **fidelity tier** as defined in [ADR 0008](docs/dev/adr/0008-fidelity-vocabulary.md): **A** `analytical`, **B** `synthetic-image`, **C** `physically-rendered`, **R** `replayed-real`, or **L** `live-physical`. A, B, C and one R study exist; L does not (see `status.md`). Do not use "Mode A/B/C/D".
- State the **prior source** when a region prior is involved: classical, simulated (`truth_perturbed_sim`), or a named learned model with its weights version and licence. A simulated prior is never reported as a learned-model result.
- Record the **scenario ID**, **seed**, **simulated duration**, and **wall-clock duration** (from `--release` builds for performance/timing numbers).
- Report failures, saturation, dropped/stale frames, and limitations alongside nominal successes.
- Never extrapolate metrics from one fidelity tier to another without re-running.
- A replayed recording is open loop, because its frames do not react to the commands. A claim about feedback needs a closed-loop run.

A new experiment needs a hypothesis, a classical baseline, a reproducible scenario, and truth that comes neither from the method under test nor from its inputs. Tune on development scenes, then fix the settings and the gate, and only then run the held-out scenes. Keep the configuration, the software versions, the logs and examples of failures.

Report the quantities that apply:

| Quantity | How to report it |
|---|---|
| Path error | Signed lateral or cross-track error in mm: RMS, p95 and maximum, measured in the part's frame against the truth. Progress and coverage separately. |
| Orientation error | Signed yaw for planar tasks, angular distance on SO(3) otherwise. State the tangent and normal conventions. |
| Stand-off error | Distance to the actual local surface, where it is observable. |
| Tracking | Coverage, false locks, lost frames, drift and time to find the part again. Count predicted and observed samples separately. |
| Perception | Boundary distance, bias, mask topology, correspondence error or pose error. IoU alone is not enough. |
| Control | Settling time, overshoot, saturation, smoothness of the commands, joint-limit margins and task completion. |
| Timing | Capture to observation, observation to command, command to motion, and end to end, each as p50, p95 and p99. Simulated and wall-clock time separately. |
| Robustness | Success rate with the scene distribution, the number of trials, the seeds and the failures. |

## Statistical Protocol

Every multi-seed comparison or success-rate claim in `docs/dev/results/` or papers/PRs must be backed by a reproducible repository command (`vg-cli study …` or `vg-cli pose-reach-mc …`) and follow these reporting rules:

- **Success rates & proportions (e.g., 95% coverage):** state counts `k/n`, exact rate `%`, two-sided **Wilson 95% score interval**, and **one-sided 95% Wilson lower bound** (`vg_eval::wilson_interval_95`, `vg_eval::wilson_lower_95_one_sided`). Count observation-level coverage once per distinct camera frame (`seq`), never repeated across intermediate control ticks.
- **What a seed varies:** say it. If only image noise changes between seeds, N counts noise draws on one scene, not scenes, and a p-value says nothing about other parts, poses or motions. Claims about robustness need a new scene per seed. Never report a fix on the seeds that exposed the failure.
- **Paired comparisons across seeds (e.g., active vs fixed view, policy ablation, estimator on/off):** run matched seed pairs (`N >= 30` for viewpoint/policy claims; `N >= 10` for large dynamic-tracking effects) with independent confounds separated. Report **wins/N**, two-sided **exact binomial paired sign-test p-value** (`p < 0.05` required before claiming a winner), **mean paired margin**, and **Student-t 95% CI**.
- **Throughput normalization alongside RMS:** always report `final_progress_frac` and `hold_fraction` next to cross-track/yaw RMS so a controller that achieves low RMS by standing in `Hold` is never presented as outperforming a moving baseline.
- **No scratch-program citations:** every benchmark number in `docs/dev/results/` must come from a checked-in `vg-cli` command or integration test.

## Upstream Coordination

The rules for changing and releasing sibling repositories are in [`AGENTS.md`](AGENTS.md#sibling-repositories). Record a gap you find upstream, and how it is bridged here, in [`docs/dev/upstream-gaps.md`](docs/dev/upstream-gaps.md).
