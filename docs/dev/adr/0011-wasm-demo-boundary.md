# ADR 0011: WebAssembly boundary for the book's live demos

Status: accepted (2026-12-06)

## Context

The book (roadmap S2) is to carry live demos: the reader changes a parameter in a chapter
and the project's own Rust code answers in the browser. The risk of such demos is a second,
simplified model written in JavaScript that drifts away from the code the book describes.

Feasibility was checked first. `vg-core`, `vg-sim`, `vg-perception`, `vg-control` and
`vg-eval`, with the pinned `etendue` and `vision-metrology` revisions, compile to
`wasm32-unknown-unknown` unchanged. One thing failed at run time: `std::time::Instant::now()`
panics on that target, and the runners use it for the wall-clock fields of the log.

## Decision

1. **New crate `crates/vg-wasm`** (`cdylib` + `rlib`, `wasm-bindgen`), a workspace member.
   It depends on `vg-core`, `vg-sim`, `vg-control` and `vg-eval`; nothing depends on it.
2. **No reimplementation.** Neither `vg-wasm` nor the JavaScript of the demos implements a
   control law, kinematics, a camera model or a simulation step. `vg-wasm` builds a
   `ScenarioConfig` or a `DlsConfig` from typed options, calls the existing functions, and
   selects, renames and copies fields of their results. The only arithmetic it adds is
   interpolating the joint angles of a sweep and the product `J(q) q_dot` (the flange twist
   that the resolver's joint velocities produce). JavaScript draws: axis scaling, norms and
   ratios of displayed quantities, nothing else.
3. **What is exposed** (`crates/vg-wasm/src/api.rs`; typings are generated into
   `vg_wasm.d.ts`):

   | JS function | Rust behind it | Used by |
   |---|---|---|
   | `poseReachRun(options)` | `vg_eval::run_pose_reach_analytical` on `g1_pose_reach_reference` with overrides (seed, law, filter, pixel noise, hand-eye error, delay, start box, duration); returns error curves, image feature tracks, the draw and `PoseReachMetrics` | chapter 5 |
   | `poseReachTrial(options)` | the same run, outcome only | chapter 5, "run N random starts" (seeds `1000 + k`, as `vg-cli pose-reach-mc`) |
   | `poseReachDefaults()`, `guidanceLaws()` | the preset's values; `GuidanceLawKind` labels and descriptions | controls |
   | `dlsSweep(options)` | `DlsVelocityResolver::resolve`, `DlsConfig::damping`, `RobotModel::{manipulability, tcp_jacobian}`, `Workcell::link_poses_world` along a joint sweep | chapter 3 |
   | `dlsDefaults()` | `DlsConfig::default()`, the built-in cell's home position, joint names | controls |
   | `parityCases()` | the fixed case list of the parity check | CI only |

   Only tier A (analytical observations) is exposed. Tier B rendering and perception compile
   to wasm but no demo needs them, so the module does not contain them.
   `run_pose_reach_analytical` runs the loop of `run_pose_reach` for tier A and refuses every other
   tier. A tier B demo would call `run_pose_reach` and add about 300 kB.
4. **Changes to existing crates**, all without effect on native results:
   - `vg-eval`: `pose_reach.rs` takes wall time through a private `WallClock`
     (`wall_clock.rs`). Native targets use `Instant` as before; on `wasm32-unknown-unknown`
     the wall-clock fields are `0.0`. Wall time never enters the simulation (invariant 7).
     The other runners still call `Instant` directly and would panic in the browser; they
     are not exposed.
   - `vg-eval`: the pose-reach loop takes its sensor (projected points or rendered images) from
     the type parameter `IMAGE` and no longer from a run-time field. The linker can then leave the
     renderer and the image processing out of a program that calls only
     `run_pose_reach_analytical`. `run_pose_reach` selects the sensor by the scenario's tier.
   - `vg-control`: the damping schedule moved from inside `DlsVelocityResolver::resolve`
     into `DlsConfig::damping`, which `resolve` calls. Same expression, now readable by
     the demo.
5. **Parity test.** `book/check-demo-parity.sh` evaluates the cases of
   `crates/vg-wasm/src/parity.rs` (four laws × reference / hand-eye error with delay and
   filter / wide start, and two DLS sweeps) natively and in the built package under Node,
   and compares every value. Booleans, strings, counts and array lengths must be identical.
   Numbers must agree within `1e-4 · max(1, |value|)`; feature pixels (stored as `f32`)
   within `1e-4` px; the deliberately ill-conditioned undamped joint rates within `1e-3`
   relative. The targets are not bit-identical because their `libm` implementations round
   differently and the closed loop carries the difference forward. Measured
   (aarch64-apple-darwin against wasm32 under Node 24, 87 809 numbers, 62 % bit-identical):
   largest difference `1.5e-6` (relative to `max(1, |value|)`), `1.5e-5` px for the pixels,
   `1.9e-6` for the undamped rates. Native tests in `crates/vg-wasm/tests/native_api.rs`
   check that the API equals `run_pose_reach` exactly and that default options are the
   preset.
6. **Build and embedding.** `book/build-demos.sh` runs `wasm-pack build --target web
   --profile wasm-release` into `book/src/demos/pkg/` (not committed). The profile
   (`opt-level = "s"`, LTO, one codegen unit, `panic = "abort"`) exists only for this build.
   `wasm-bindgen` is pinned exactly because `wasm-pack` downloads the command-line tool of
   the same version. The binary has 1492 kB (557 kB with `gzip -9`), and the script fails above
   1.6 MB. This limit guards point 3: with the renderer and the image processing the binary has
   1791 kB, so the build fails if they come back. A large part of the rest is the reader of a whole
   `etendue` scene, which the built-in cell file needs
   ([ADR 0020](0020-cell-file-and-task-type.md)).
   Demos are plain ES modules in `book/src/demos/` with hand-written SVG; a chapter embeds
   one with `<div class="vg-demo" data-demo="...">`. `book/theme/demos-loader.js` (on every
   page, under 2 kB) does nothing without such an element and otherwise loads the modules
   and the package when the demo nears the viewport. Without the package the element shows
   a "live demo not built" note, so `mdbook build book` works without the wasm toolchain.

## Consequences

- A change to a guidance law, the resolver or the pose-reach runner changes the demos with
  the next book build; there is nothing to keep in step by hand except the option names.
- The demos add `wasm-bindgen`, `js-sys` and `serde-wasm-bindgen` to native
  `cargo build/test --workspace` (a few seconds). The wasm build itself runs only in the
  `book` CI job and the Pages workflow.
- The download is about 0.56 MB compressed, mostly cell file and URDF/XML parsing, `serde_json` and
  `nalgebra` code reached through the workcell. Reducing it would need a kinematic model
  constructor upstream that does not parse URDF at run time; not pursued.
- The demo's conditions go beyond the `vg-cli` flags (pixel noise, hand-eye error and start
  box have none). Each demo prints the equivalent command when one exists and says so when
  it does not.
- Demo runs block the page's main thread: about 5 ms per 5 s run. Batches yield to the
  browser every ~40 ms. A worker would be needed before exposing tier B.
