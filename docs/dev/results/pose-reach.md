# Pose reach and guidance-law comparison (G1)

Measured results, moved unchanged from `docs/dev/status.md` on 2026-12-22. Tiers are defined in [ADR 0008](../adr/0008-fidelity-vocabulary.md); the current state and the known limitations are in [`status.md`](../status.md).

## G1 Pose Reach with Guidance-Law Comparison (tiers A and B)

Task, laws, estimator and metric definitions: [ADR 0009](../adr/0009-pose-reach-and-guidance-law-interface.md). Every table below except those for a tilted camera is the unedited output of `cargo run --release -p vg-cli -- pose-reach-mc <scenario> --trials N` (tier B tables re-measured under the lit cell model of ADR 0012; the tier A reference table was re-run and is identical) (base seed 1000; trial `k` uses seed `1000 + k` for every law, so all rows of a table share the same part poses and start poses). Tolerance 1.0 mm / 0.5°. Part pose uniform in ±30 mm, ±30°; start offset from the goal ±35 mm lateral, 0 to +60 mm stand-off, ±25° about the optical axis, ±6° tilt (wide-start scenario: ±60 mm, −40 to +120 mm, ±170°, ±12°), conditioned on the part being fully in view. Run length 5 s (wide start: 8 s), `dt = 0.01 s`, 25 Hz camera.

Column meanings: *FOV exit* — trials in which a model point left the true image at any step; *Obs loss* — trials with at least one frame that gave no usable measurement; *Sat. steps* — mean share of steps on which a joint limit clipped the command (every run saturates acceleration briefly at the start); *Sing. guard* — trials in which the singularity guard acted; *Stopped* — trials ending in a latched safety stop. "+ estimator" is the target pose filter with delay compensation; it does not apply to look-then-move.

**Tier A reference** — exact projected model points + independent 0.15 px noise per point, N = 200. Scenario `g1_pose_reach_reference`. Perturbations: pixel noise 0.15 px; hand-eye error [0.0, 0.0, 0.0] mm / 0.0 deg; delay 0 ms ± 0 ms; camera 25 Hz. Wall time 0.5 s for 1400 runs of 5.0 s simulated time each.

| Law | Success | Pos err p50 / p95 (mm) | Rot err p50 / p95 (deg) | Converge p50 / p95 (s) | FOV exit | Obs loss | Sat. steps | Sing. guard | Stopped | Path (mm) | Peak (mm/s) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Look-then-move | 200/200 (100%) | 0.045 / 0.094 | 0.036 / 0.095 | 1.58 / 1.73 | 0/200 | 0/200 | 3.2% | 0/200 | 0/200 | 43.8 | 99.8 |
| PBVS | 200/200 (100%) | 0.009 / 0.018 | 0.007 / 0.021 | 1.58 / 1.72 | 0/200 | 0/200 | 3.2% | 0/200 | 0/200 | 44.0 | 99.8 |
| PBVS + estimator | 200/200 (100%) | 0.009 / 0.018 | 0.007 / 0.021 | 1.58 / 1.72 | 0/200 | 0/200 | 3.2% | 0/200 | 0/200 | 43.9 | 99.8 |
| IBVS | 112/200 (56%) | 0.900 / 1.842 | 0.176 / 0.359 | 4.76 / 4.98 | 0/200 | 0/200 | 35.0% | 0/200 | 0/200 | 83.5 | 93.7 |
| IBVS + estimator | 200/200 (100%) | 0.009 / 0.018 | 0.007 / 0.021 | 1.64 / 1.85 | 0/200 | 0/200 | 3.3% | 0/200 | 0/200 | 44.8 | 88.2 |
| Hybrid 2.5D | 66/200 (33%) | 1.258 / 2.541 | 0.223 / 0.481 | 4.89 / 4.99 | 0/200 | 0/200 | 49.1% | 0/200 | 0/200 | 98.4 | 113.7 |
| Hybrid 2.5D + estimator | 200/200 (100%) | 0.009 / 0.018 | 0.007 / 0.021 | 1.56 / 1.70 | 0/200 | 0/200 | 3.2% | 0/200 | 0/200 | 44.2 | 107.0 |

Result: with independently noisy points the unfiltered image-space laws are noise-limited near the 1 mm tolerance (IBVS 56 %, hybrid 33 %) and saturate acceleration on 35–49 % of steps; the weakly observable tilt/translation direction turns pixel noise into millimetres at a 0.30 m stand-off. PBVS constrains the pose to the table plane and is not affected. Re-projecting a filtered planar pose removes the effect for IBVS and the hybrid law (200/200).

**Tier A wide start box** — same observations, much larger start offsets, N = 200. Scenario `g1_pose_reach_wide_start`. Perturbations: pixel noise 0.15 px; hand-eye error [0.0, 0.0, 0.0] mm / 0.0 deg; delay 0 ms ± 0 ms; camera 25 Hz. Wall time 0.7 s for 1400 runs of 8.0 s simulated time each.

| Law | Success | Pos err p50 / p95 (mm) | Rot err p50 / p95 (deg) | Converge p50 / p95 (s) | FOV exit | Obs loss | Sat. steps | Sing. guard | Stopped | Path (mm) | Peak (mm/s) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Look-then-move | 200/200 (100%) | 0.045 / 0.104 | 0.041 / 0.114 | 2.49 / 3.35 | 10/200 | 18/200 | 11.3% | 0/200 | 0/200 | 78.6 | 97.4 |
| PBVS | 184/200 (92%) | 0.010 / 26.581 | 0.008 / 38.370 | 2.41 / 3.30 | 16/200 | 18/200 | 11.0% | 0/200 | 16/200 | 75.8 | 97.5 |
| PBVS + estimator | 192/200 (96%) | 0.009 / 0.021 | 0.006 / 0.025 | 2.45 / 3.33 | 10/200 | 18/200 | 11.2% | 0/200 | 8/200 | 77.2 | 97.5 |
| IBVS | 101/200 (50%) | 0.988 / 533.146 | 0.185 / 133.210 | 7.81 / 7.99 | 37/200 | 37/200 | 37.7% | 43/200 | 36/200 | 364.3 | 293.3 |
| IBVS + estimator | 170/200 (85%) | 0.010 / 542.931 | 0.008 / 127.778 | 2.70 / 4.98 | 35/200 | 36/200 | 12.8% | 41/200 | 29/200 | 324.6 | 284.1 |
| Hybrid 2.5D | 65/200 (32%) | 1.258 / 2.476 | 0.231 / 0.450 | 7.92 / 7.99 | 0/200 | 4/200 | 52.6% | 0/200 | 1/200 | 174.0 | 121.3 |
| Hybrid 2.5D + estimator | 200/200 (100%) | 0.009 / 0.018 | 0.006 / 0.019 | 2.49 / 3.34 | 1/200 | 4/200 | 10.9% | 0/200 | 0/200 | 88.9 | 114.8 |

Result: IBVS fails on large rotations about the optical axis — the camera retreats along the axis, the part leaves the image, the singularity guard acts and the law stops (failed trials end hundreds of millimetres away). PBVS loses the part on its straight Cartesian path in 16/200 trials and stops. The hybrid law never reaches the singularity guard and stops in 1/200 trials without the filter and 0/200 with it; with the filter it succeeds on 200/200, without it it is noise-limited as in the reference scenario. Look-then-move succeeds on 200/200: it needs only its first image. Its success here depends on perfect assumed calibration.

**Tier B nominal** — part pose measured from rendered images, no calibration error, N = 50. Scenario `g1_pose_reach_nominal`. Perturbations: image noise 2.0 DN; hand-eye error [0.0, 0.0, 0.0] mm / 0.0 deg; delay 0 ms ± 0 ms; camera 25 Hz. Wall time 70.7 s for 350 runs of 5.0 s simulated time each (flat model: 38.6 s).

| Law | Success | Pos err p50 / p95 (mm) | Rot err p50 / p95 (deg) | Converge p50 / p95 (s) | FOV exit | Obs loss | Sat. steps | Sing. guard | Stopped | Path (mm) | Peak (mm/s) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Look-then-move | 50/50 (100%) | 0.019 / 0.033 | 0.005 / 0.022 | 1.57 / 1.68 | 0/50 | 0/50 | 3.1% | 0/50 | 0/50 | 45.2 | 103.7 |
| PBVS | 50/50 (100%) | 0.027 / 0.033 | 0.020 / 0.022 | 1.57 / 1.68 | 0/50 | 0/50 | 3.1% | 0/50 | 0/50 | 45.2 | 103.7 |
| PBVS + estimator | 50/50 (100%) | 0.027 / 0.033 | 0.020 / 0.022 | 1.57 / 1.68 | 0/50 | 0/50 | 3.1% | 0/50 | 0/50 | 45.2 | 103.7 |
| IBVS | 50/50 (100%) | 0.333 / 0.342 | 0.014 / 0.016 | 1.47 / 1.63 | 0/50 | 0/50 | 4.6% | 0/50 | 0/50 | 46.3 | 92.0 |
| IBVS + estimator | 50/50 (100%) | 0.027 / 0.033 | 0.020 / 0.022 | 1.65 / 1.83 | 0/50 | 0/50 | 3.2% | 0/50 | 0/50 | 45.9 | 88.7 |
| Hybrid 2.5D | 50/50 (100%) | 0.333 / 0.342 | 0.014 / 0.016 | 1.42 / 1.60 | 0/50 | 0/50 | 4.3% | 0/50 | 0/50 | 45.9 | 115.5 |
| Hybrid 2.5D + estimator | 50/50 (100%) | 0.027 / 0.033 | 0.020 / 0.022 | 1.55 / 1.68 | 0/50 | 0/50 | 3.1% | 0/50 | 0/50 | 45.4 | 110.3 |

Result: every law succeeds on every trial. Final errors are small and nearly identical across trials because they are the deterministic bias of the measurement at the goal view: 0.027 mm for the rigid pose, 0.33 mm for the similarity features used by unfiltered IBVS and hybrid (flat model: 0.025 mm and 0.14 mm). The similarity-feature bias more than doubled under the lit model; its source (apparent size of a part with side walls and a shadow) has not been isolated. It is still a third of the 1 mm tolerance.

**Tier B hand-eye mismatch** — true eye-in-hand camera differs from the assumed one by [2.0, −1.5, 3.0] mm and 1.0° about the optical axis, N = 50. Scenario `g1_pose_reach_calib_mismatch`. Perturbations: image noise 2.0 DN; hand-eye error [2.0, -1.5, 3.0] mm / 1.0 deg; delay 0 ms ± 0 ms; camera 25 Hz. Wall time 77.9 s for 350 runs of 5.0 s simulated time each (flat model: 42.1 s; measured while a light single-run job shared the machine).

| Law | Success | Pos err p50 / p95 (mm) | Rot err p50 / p95 (deg) | Converge p50 / p95 (s) | FOV exit | Obs loss | Sat. steps | Sing. guard | Stopped | Path (mm) | Peak (mm/s) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Look-then-move | 0/50 (0%) | 3.095 / 3.277 | 0.006 / 0.021 | did not converge | 0/50 | 0/50 | 3.1% | 0/50 | 0/50 | 47.6 | 108.4 |
| PBVS | 0/50 (0%) | 3.000 / 3.001 | 0.010 / 0.011 | did not converge | 0/50 | 0/50 | 3.1% | 0/50 | 0/50 | 47.6 | 108.3 |
| PBVS + estimator | 0/50 (0%) | 3.000 / 3.001 | 0.010 / 0.011 | did not converge | 0/50 | 0/50 | 3.1% | 0/50 | 0/50 | 47.6 | 108.4 |
| IBVS | 50/50 (100%) | 0.338 / 0.344 | 0.013 / 0.016 | 1.48 / 1.64 | 0/50 | 0/50 | 4.6% | 0/50 | 0/50 | 46.3 | 91.7 |
| IBVS + estimator | 0/50 (0%) | 3.000 / 3.001 | 0.010 / 0.011 | did not converge | 0/50 | 0/50 | 3.3% | 0/50 | 0/50 | 48.2 | 93.3 |
| Hybrid 2.5D | 50/50 (100%) | 0.338 / 0.344 | 0.013 / 0.016 | 1.42 / 1.60 | 0/50 | 0/50 | 4.3% | 0/50 | 0/50 | 45.9 | 115.1 |
| Hybrid 2.5D + estimator | 0/50 (0%) | 3.000 / 3.001 | 0.010 / 0.011 | did not converge | 0/50 | 0/50 | 3.1% | 0/50 | 0/50 | 47.9 | 115.7 |

Result: the laws separate. Unfiltered IBVS and hybrid servo the apparent size of the part and reach the true stand-off (50/50, 0.338 mm; flat model 0.145 mm). Look-then-move and PBVS place the nominal-size part on the assumed table plane, which is 3 mm off along the optical axis, and stop 3.0 mm from the goal (0/50); look-then-move additionally keeps the lateral error of its single look (3.1–3.3 mm). **The filter turns the success of IBVS and hybrid into the same 3.0 mm failure**, because it re-projects a pose-based reconstruction. Lateral and yaw components of the hand-eye error are rejected by every closed-loop law.

**What these results are about: a goal that is a camera pose** (2026-12-23, tier B, seed 703, one run per law). The camera is scored. PBVS and look-then-move get the goal as numbers, the image-based laws get the image that belongs to it. If that image is taken with the tool in place, a constant hand-eye error is in both and cancels. A goal given in coordinates of the part is another task: the robot program places the tool through the assumed hand-eye calibration, and the error stays. The summary logs the tool's error for that case (`tool_miss_if_goal_from_part_mm`, `_deg`) and does not score it. It is measured on the declared camera axis, as far from the camera as the part's origin is at the goal:

| Law | Camera, scored (mm / deg) | Tool, for a goal in part coordinates (mm / deg) |
|---|---:|---:|
| Look-then-move | 3.080 / 0.005 | 2.103 / 1.005 |
| PBVS | 3.000 / 0.011 | 2.554 / 1.011 |
| IBVS | 0.336 / 0.013 | 3.670 / 1.013 |
| Hybrid 2.5D | 0.336 / 0.013 | 3.670 / 1.013 |

Expected for the image-based laws was the whole calibration error, 3.905 mm. The measured value is smaller because the camera itself ends 0.33 mm too close to the part, against the 3 mm of the calibration error along the optical axis: √(2.01² + 1.53² + 2.67²) = 3.67. Without a calibration error the tool misses by the same 0.33 mm as the camera. For the tool, the laws that win here are the worst ones in these runs.

**On rendered images no law rejects a tilt of the camera.** The same runs with a hand-eye error of 1° about the camera's x axis and nothing else: IBVS and hybrid end 5.263 mm and 1.00° from the goal, PBVS 5.256 mm and 1.00°, look-then-move 5.472 mm and 1.00°. About the y axis it is 5.33 mm for IBVS, hybrid and PBVS. Ten trials per law from base seed 1000 (2027-01-01, scenario `g1_pose_reach_nominal`) agree: 0/10 for every law about either axis, median 5.263 mm (x) and 5.331 mm (y) for IBVS and hybrid. "Image-based laws reject the hand-eye error" therefore holds at tier B for the shift and the yaw of the preset, not in general.

**With corners measured directly in the image, IBVS and hybrid reject the tilt** (2027-01-01, tier A, N = 200, base seed 1000). This corrects the earlier text, which said without the restriction to tier B that no law rejects a tilt. Scenario `g1_pose_reach_reference` with `calibration_mismatch.eih_dtilt_deg = [1, 0]` and the corner noise `timing.pixel_noise_std_px` of the first column; success and median position error:

| Corner noise (px) | Look-then-move | PBVS | IBVS | Hybrid 2.5D | PBVS, IBVS, hybrid + estimator |
|---:|---:|---:|---:|---:|---:|
| 0.01 | 0/200, 5.897 mm | 0/200, 5.272 mm | 200/200, 0.060 mm | 200/200, 0.075 mm | 0/200, 5.272 mm |
| 0.05 | 0/200, 5.900 mm | 0/200, 5.272 mm | 200/200, 0.295 mm | 196/200, 0.386 mm | 0/200, 5.272 mm |
| 0.10 | 0/200, 5.905 mm | 0/200, 5.272 mm | 168/200, 0.598 mm | 132/200, 0.781 mm | 0/200, 5.272 mm |
| 0.15 | 0/200, 5.903 mm | 0/200, 5.272 mm | 112/200, 0.900 mm | 65/200, 1.258 mm | 0/200, 5.272 mm |

About the y axis the success counts differ by at most one trial, and PBVS ends at 5.301 mm. At 0.15 px IBVS and hybrid do as well as in the tier A reference table, which has no calibration error (112/200 and 66/200): what limits them is the noise, not the tilt.

The two tiers differ in the features. At tier B the corners come from a similarity fit to the outline (position, yaw, size) that is lifted to the table and projected back through the assumed camera (`part_pose.rs`). Lifting and projecting cancel for a shift, a yaw and a change of size, but the fit has no parameter for the perspective that a tilt adds. Not measured: an outline fit with perspective inside the loop.

Success at 1° about x with the two-sided 95 % Wilson interval and the one-sided 95 % lower bound (%):

| Corner noise (px) | IBVS | Hybrid 2.5D |
|---:|---|---|
| 0.01 | 200/200 = 100.0 % [98.1, 100.0], ≥ 98.7 | 200/200 = 100.0 % [98.1, 100.0], ≥ 98.7 |
| 0.05 | 200/200 = 100.0 % [98.1, 100.0], ≥ 98.7 | 196/200 = 98.0 % [95.0, 99.2], ≥ 95.6 |
| 0.10 | 168/200 = 84.0 % [78.3, 88.4], ≥ 79.3 | 132/200 = 66.0 % [59.2, 72.2], ≥ 60.3 |
| 0.15 | 112/200 = 56.0 % [49.1, 62.7], ≥ 50.2 | 65/200 = 32.5 % [26.4, 39.3], ≥ 27.3 |

For 0/200 the upper end of the interval is 1.9 %, for 0/10 it is 27.8 %. Each seed draws a new part pose, start pose and corner noise; the tilt is the same in all trials.

`vg-cli pose-reach-mc` has no option for the two settings. Trial `k` of the table is the run with seed `1000 + k`:

```bash
vg-cli export-config g1_pose_reach_reference \
  | jq '.calibration_mismatch.eih_dtilt_deg = [1, 0] | .timing.pixel_noise_std_px = 0.05' > tilt.json
for k in $(seq 0 199); do vg-cli run --config tilt.json --law ibvs --seed $((1000 + k)); done
```

**Tier B latency** — staged pipeline latency of about 118 ms ± 20 ms between exposure and arrival, N = 50. Scenario `g1_pose_reach_latency`. Perturbations: image noise 2.0 DN; hand-eye error [0.0, 0.0, 0.0] mm / 0.0 deg; staged latency 118 ms ± 20 ms; camera 25 Hz. Wall time 72.7 s for 350 runs of 5.0 s simulated time each (flat model: 40.3 s; measured while a light single-run job shared the machine).

| Law | Success | Pos err p50 / p95 (mm) | Rot err p50 / p95 (deg) | Converge p50 / p95 (s) | FOV exit | Obs loss | Sat. steps | Sing. guard | Stopped | Path (mm) | Peak (mm/s) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Look-then-move | 50/50 (100%) | 0.019 / 0.033 | 0.005 / 0.022 | 1.70 / 1.80 | 0/50 | 0/50 | 3.1% | 0/50 | 0/50 | 45.2 | 103.7 |
| PBVS | 50/50 (100%) | 0.027 / 0.033 | 0.020 / 0.022 | 1.70 / 1.80 | 0/50 | 0/50 | 3.1% | 0/50 | 0/50 | 45.2 | 103.7 |
| PBVS + estimator | 50/50 (100%) | 0.027 / 0.033 | 0.020 / 0.022 | 1.70 / 1.80 | 0/50 | 0/50 | 3.1% | 0/50 | 0/50 | 45.2 | 103.7 |
| IBVS | 50/50 (100%) | 0.332 / 0.341 | 0.014 / 0.016 | 1.09 / 1.25 | 0/50 | 0/50 | 6.3% | 0/50 | 0/50 | 47.5 | 96.8 |
| IBVS + estimator | 50/50 (100%) | 0.027 / 0.033 | 0.020 / 0.022 | 1.76 / 1.95 | 0/50 | 0/50 | 3.2% | 0/50 | 0/50 | 45.9 | 88.7 |
| Hybrid 2.5D | 50/50 (100%) | 0.332 / 0.341 | 0.014 / 0.016 | 0.93 / 1.09 | 0/50 | 0/50 | 5.6% | 0/50 | 0/50 | 46.5 | 124.8 |
| Hybrid 2.5D + estimator | 50/50 (100%) | 0.027 / 0.033 | 0.020 / 0.022 | 1.67 / 1.79 | 0/50 | 0/50 | 3.1% | 0/50 | 0/50 | 45.4 | 110.3 |

Result: every law succeeds. Unfiltered IBVS and hybrid act on features about 118 ms old; they converge sooner (p50 1.09 s and 0.93 s against 1.70 s for PBVS) at a higher peak speed (hybrid 125 mm/s against 110 mm/s with the filter), without leaving the tolerance afterwards. With the filter their transient matches PBVS. A single-run probe on `g1_pose_reach_nominal` (seed 702, scalar `--delay-ms`, re-run under the lit model with the same outcome): all closed-loop laws, with and without the filter, still succeed at 160 ms. At 240 ms the staleness hysteresis makes the monitor hold and then latch `Stopped` after 0.5 s; the run ends 63.820 mm from the goal (47–51 mm before the hysteresis, for every closed-loop law). That limit was probed on one seed only.

**Single runs at the scenario seeds** (gates in `crates/vg-eval/tests/g1_pose_reach.rs`; final position error in mm, `—` = not within tolerance):

| Scenario | Tier | Seed | Look-then-move | PBVS | IBVS | IBVS + est. | Hybrid 2.5D | Hybrid + est. |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| `g1_pose_reach_reference` | A | 701 | 0.061 | 0.002 | 0.918 | 0.002 | 1.004 — | 0.002 |
| `g1_pose_reach_nominal` | B | 702 | 0.018 | 0.025 | 0.330 | 0.025 | 0.330 | 0.025 |
| `g1_pose_reach_calib_mismatch` | B | 703 | 3.080 — | 3.000 — | 0.336 | 3.000 — | 0.336 | 3.000 — |
| `g1_pose_reach_latency` | B | 704 | 0.021 | 0.027 | 0.331 | 0.027 | 0.331 | 0.027 |

**Part-pose measurement (tier B, no calibration error).** First image of 24 seeded draws over the part and start boxes (`cargo test --release -p vg-eval --test g1_pose_reach -- --nocapture`): maximum error 0.029 mm in position, 0.038° in yaw, 0.19 px on the model-point features (gate: 0.15 mm, 0.15°, 0.3 px; flat model: 0.009 mm, 0.040°, 0.12 px). Over a whole nominal run (`vg-cli run g1_pose_reach_nominal --law pbvs`, seed 702, 125 frames): RMS 0.022 mm / 0.020°. The rendered part is a lit, band-limited plate on a matte table, with no clutter and exact geometry; these figures say nothing about real images.

What these results do not show: one part shape; a static, planar part; no clutter, occlusion or photometric stress; kinematic robot; tier B Monte Carlo at N = 50 from one base seed; IBVS uses the constant goal stand-off as depth and the hybrid law takes the plane normal from the task. The Studio shows G1 single runs, a law comparison and Monte Carlo trials; these views were checked in a browser, not covered by automated UI tests.

## Detection error in three dimensions (2026-12-22, tiers A and B)

The part-pose error that a pose-reach report states next to the guidance result (`detection`) was the distance in the table plane. A camera 5 mm too high gave an error of 0.079 mm. The error now includes the height, and the tilt of the measured part plane is reported as its own value (`tilt_err_deg`). With one camera the height and the tilt are assumed and not measured, so the five G1 presets keep their values, with a tilt error of 0. The tables above do not contain this error.
