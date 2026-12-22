# Embedded deployment and the parity contract

## The idea

Everything in this book runs on a desktop computer, on images made by the simulator.
A deployed guidance system runs on an embedded computer beside the robot, on images
from a camera. Two questions separate the one from the other.

1. **Does the code work on recorded images, outside the simulator's loop?** This needs
   a way to feed stored frames, with their timestamps and robot poses, through the
   same perception and control code.
2. **Does the embedded computer compute the same thing as the desktop?** A different
   processor, compiler target and numerical library give slightly different results.
   Small differences are harmless; a different branch taken in the tracker is not. This
   needs an agreed, step-by-step comparison of two runs on the same input, with stated
   tolerances: a *parity contract*.

The project has a file format for the first and a comparison function for the second.
**It has nothing else.** No camera image has been recorded, no embedded device has run
the code, and no device log exists. This chapter is short because there is little to
report, and it says exactly what the two pieces do.

## A replay dataset

A *replay dataset* is a directory with a `manifest.json` and a sequence of PNG images
(`crates/vg-eval/src/replay_dataset.rs`). The manifest holds everything the pipeline
needs besides the pixels:

```rust
pub struct ReplayDatasetManifest {
    pub schema_version: u32,
    pub dataset_id: String,
    pub fidelity: FidelityTier,
    pub assumed_calibration: CalibrationSet,
    pub shape_preset: Option<ShapePreset>,
    pub initial_prior_table_mm: Vec<[f32; 2]>,
    pub closed: bool,
    pub contour_control: ContourControlConfig,
    pub gate: AcceptanceGate,
    pub frames: Vec<ReplayFrameEntry>,
}
```

and for each frame:

```rust
pub struct ReplayFrameEntry {
    pub frame_id: u64,
    pub capture_time_s: f64,
    pub arrival_time_s: f64,
    pub image_path: String,
    pub assumed_world_se3_camera: Isometry3<f64>,
    pub q_at_capture: Vec<f64>,
    pub optional_true_world_se3_object: Option<Isometry3<f64>>,
}
```

The per-frame fields are those that chapter 8 identified as necessary: the capture
time, the arrival time, and the camera pose and joint angles **at capture**. A
recording that lacks them cannot be replayed correctly, whatever the image quality.

`run_replay_dataset` processes the frames in order. For each one it loads the PNG,
runs `track_local_edge` (chapter 6) with the frame's camera pose and the manifest's
prior outline, wraps the result in an `ObservationEnvelope`, and calls
`ContourFollowerController::step` (chapter 7) with the recorded joint angles. The
output is an `ExperimentLog` like that of any simulated run.

What replay is and is not:

- **It is open-loop for the robot.** The commands are computed and logged; they move
  nothing. The next frame is whatever was recorded. Replay tests perception and the
  computation of commands. It cannot test whether those commands would have kept the
  camera on the edge.
- **One step per frame.** The controller is called once per image, at the arrival
  time; the 100 Hz control steps between frames are not reproduced.
- **Only the planar contour task** with the local edge tracker. No pose-reach, no
  laser, no recovery tiers.
- **The `fidelity` field is a declaration.** It is copied from the manifest into the
  log without any check. A manifest can claim any tier.
- **Errors need truth.** With a true object pose per frame (available for simulated
  data only) the log contains errors against the true shape. Without it, the logged
  "cross-track error" is the tracker's own measured lateral offset. The log fields
  named `true_world_se3_tcp` and `true_world_se3_cam` are filled with the *assumed*
  camera pose in both cases.

## The parity contract

`compare_desktop_vs_device` in `crates/vg-studies/src/embedded_contract.rs` compares two
`ExperimentLog`s step by step:

```rust
pub struct ParityTolerance {
    pub max_obs_lat_diff_mm: f64,          // default 0.05
    pub max_sigma_diff_mm: f64,            // default 0.05
    pub max_twist_diff_mps: f64,           // default 0.005
    pub require_exact_status_match: bool,  // default true
}
```

| Compared at each step | Tolerance |
|---|---|
| observed lateral offset of the edge | 0.05 mm |
| reported lateral standard deviation | 0.05 mm |
| commanded flange twist, **three linear components** | 5 mm/s each |
| `ObservationStatus` | identical |
| `ControllerStatus` | identical |

A different number of steps is a failure.

The choice of quantities follows the structure of the pipeline. The observed offset
tests perception numerically. The statuses test its *decisions*: a tracker that
reports `Lost` on the device where the desktop reports `Valid` has taken a different
branch, however close the numbers. The twist tests control.

**What is not compared**, as the module's own documentation states: the three angular
components of the twist, the joint velocity commands, the measured direction of the
edge, and all timing. A device that computed a wrong rotation command, or took ten
times as long, would pass. The 5 mm/s tolerance on the linear twist is also wide
against travel speeds of 30–45 mm/s.

## Showcase

Both pieces are exercised by one test, on simulated data:

```bash
cargo test --release -p vg-eval --test replay -- --nocapture
```

```text
Replay ingestion (synthetic frames): steps=15 ct_rms=0.179mm usable=15
```

The test renders 15 frames of an E4 run with the simulator, writes them as PNG files
with a manifest (`write_synthetic_replay_dataset`, which tags the dataset
`SyntheticImage`), and replays them: 15 of 15 frames tracked, 0.179 mm RMS against the
true shape. (Tier B, 15 frames, one run.) This shows that the format round-trips and
that the tracker gives the same kind of result on a stored PNG as on an image in
memory. Since the frames come from the same rasteriser, it says nothing about recorded
images.

A manifest written this way can be replayed from the command line:

```bash
vg-cli replay-dataset --manifest path/to/manifest.json --out replay.json
```

There is no command that writes a dataset; the writer is a library function used by
the test.

The comparison can be run on any two logs:

```bash
vg-cli run e4_eye_in_hand_contour_follow --out e4.json
vg-cli diff-embedded --desktop e4.json --device e4.json
```

```text
Log parity comparison (linear twist only): steps=450 max_obs_lat_diff=0.0000mm max_sigma_diff=0.0000mm max_twist_diff=0.00000m/s status_mismatches=0 mode_mismatches=0 passed=true
```

A log compared with itself passes. That is all this output shows. The parity test in
the repository does one thing more: it compares a log with a copy altered by hand, and
checks that small alterations (0.012 mm, 1 mm/s) pass and large ones (an offset of
0.95 mm, one changed status) fail. It tests the comparison function. It is not a
comparison between two machines.

For an impression of what a failing comparison looks like, two *different* desktop
runs can be compared, for example the E4 run with the log of `e4_harsh_photometric`:
the command reports a maximum difference of the observed offset of 0.147 mm, above the
0.05 mm tolerance, and exits with a non-zero status. This compares two scenarios, not
two platforms, and serves only to show the mechanism.

There is no Studio view for this chapter.

## What would be needed

For the record, the steps between the present state and a parity result, none of which
has been taken:

1. Record images from a real camera with synchronised joint data, with calibration
   performed on that camera (tier R), or render physically based images (tier C). The
   project has no recording from such a camera with joint data over time; its real images
   are single photographs of a calibration board. It has a few offline tier C datasets (Blender Cycles, replayed
   in tests), none of them from a device camera.
2. Build the perception and control crates for the embedded target and run a replay
   dataset there, writing an `ExperimentLog`.
3. Compare that log with the desktop log of the same dataset.
4. Extend the comparison to angular twist, joint commands and per-stage timing, and
   set tolerances from measured platform differences instead of assumed ones.

## Limitations

- **No device log exists.** Every statement about embedded behaviour would be
  speculation; the book makes none.
- **No real image exists** in the repository. The replay path has run only on tier B
  frames from the simulator's own rasteriser.
- **The comparison covers linear twist only**, with tolerances that were chosen, not
  derived.
- **Replay is open-loop**, one step per frame, for one task.
- **The tier label of a dataset is unverified.**

## References

No literature is cited for this chapter. Project documents (listed in
[chapter 15](ch15-references.md)): `docs/dev/adr/0007-replay-and-embedded-imx95-contract.md` (with its
amendment) and `docs/dev/adr/0008-fidelity-vocabulary.md`.

## Exercises

1. A recording has images and capture times but no joint angles. Which step of
   `run_replay_dataset` fails to be meaningful, and what error does equation (8.4)
   predict for a camera travelling at 40 mm/s if the pose is taken 50 ms late?
2. Replay is open-loop for the robot. Give an example of a controller defect that
   replay would reveal, and one that it cannot reveal.
3. Two platforms produce observed lateral offsets that differ by 0.03 mm on every
   frame, and one frame in 500 where one reports `Lost` and the other `Valid`. Does
   the comparison pass? Which of the two differences matters more in operation?
4. Propose tolerances for the angular twist and for per-step processing time, and
   state what measurement each tolerance should be derived from.
