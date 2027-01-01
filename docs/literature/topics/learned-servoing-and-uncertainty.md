# Learned servoing and uncertainty

*Text* means that the numbers come from the full text, which was searched and not read end to end. Nothing here was reproduced.

## Servo laws: reported final errors

| Method | Setting | Final error | Classical law in the same paper | Read |
|---|---|---|---|---|
| [ViT-VS](https://arxiv.org/abs/2503.04545) | simulation, unperturbed | 18.6 mm | SIFT-IBVS 1.2 mm | text |
| [ART-VS](https://arxiv.org/abs/2606.19089) | simulation, perturbed | 10.1 mm, 95.4 % converge | AKAZE-IBVS 0.9 mm, 64.8 % converge | text |
| [CNS](https://arxiv.org/abs/2309.09047) | real, easy scene, 60 runs | 0.31 mm, 100 % converge | SIFT-IBVS 0.84 mm, 98 % converge | text |
| [CNSv2](https://arxiv.org/abs/2503.00132) | real, four objects | 0.47 to 7.6 mm | none; IBVS on learned RoMa matches 0.70 to 15.6 mm | text |
| [VGM-VS](https://arxiv.org/abs/2609.28312) | real, memory-module insertion | 0.95 to 1.15 mm; 4.2 mm at 50 % occlusion | ORB-IBVS 3.5 to 3.7 mm; 7.3 mm | text |
| [Neural Jacobian Fields](https://arxiv.org/abs/2407.08722) | real, 3D-printed arm | under 6 mm | none | text |

VGM-VS trains its camera head for about two hours per scene on eight GPUs, from a two-minute recorded motion.

## What the numbers show

**Learned features widen convergence.** Under occlusion and noise, ART-VS converges far more often than any keypoint law in its table. Where the keypoint laws do converge, they end closer.

**Learned control can also end closer.** CNS and VGM-VS both do. CNS uses the same SIFT matches as its baseline, so its gain comes from the policy.

## What they do not show

**Repeatability is not accuracy.** VGM-VS measures the final pose against the robot pose at which the reference image was taken, and describes no independent instrument. An error shared by both poses, such as a robot calibration error near them, cancels. The number says how well the arm returns to a taught view, not how well it reaches a CAD pose or a dimension on a drawing.

**The classical side is weak.** The baselines above are laws on matched keypoints. None of the tables used here includes subpixel edges, a calibrated target or a laser line. Direct photometric servoing appears in the ViT-VS table, in simulation, and reaches 0.00 mm without perturbation.

**Averages hide failures.** VGM-VS averages the error over converged runs only. Read final error and convergence rate together.

**End-to-end policies are not a baseline here.** In [FINEST](https://arxiv.org/abs/2612.04960), policies trained on direct insertions in simulation fall from 49–61 % to 4–16 % success when the clearance shrinks from 1.0 to 0.5 mm. Demonstrations that explore through contact raise the averages from 10–16 % to 68–78 %, so the gain comes from contact strategy (*text*).

## Verdict

CNS (MIT licence) is a useful learned baseline. Watch CNSv2 and VGM-VS. Skip ViT-VS, ART-VS, Neural Jacobian Fields and end-to-end policies for millimetre guidance.

A fair test gives every law the same start poses, latency and occlusion, includes a subpixel edge law, and reports convergence rate, final error against truth and final error against the taught pose as three separate numbers.

These papers support testing a learned law for the approach phase in simulation. They do not support letting one declare convergence.

## Conformal accept/reject gate

[Yang and Pavone](https://arxiv.org/abs/2303.12246) calibrate learned keypoints with split conformal prediction (*text*). The same method gives a gate:

1. Fix the model, the refinement and a nonconformity score `s`, such as pose error divided by the predicted standard deviation.
2. Collect `n` scenes with known truth that were used neither for training nor for tuning. Compute one score per scene.
3. Choose the error rate `ε`. Let `q` be the `⌈(n+1)(1−ε)⌉`-th smallest score. This needs `n ≥ (1−ε)/ε`: 9 scenes for 10 %, 99 for 1 %.
4. For a new scene, form the region of all poses whose score is at most `q`.
5. Accept only if the whole region lies within the task tolerance. Otherwise reject, or take another view.

**What it guarantees.** The region contains the truth with probability at least `1−ε`. An accepted pose outside the tolerance requires that the region missed the truth, so `P(accepted and wrong) ≤ ε`. Among accepted poses only, the bound is weaker: `ε / P(accepted)`.

**What it assumes.** Calibration scenes and the new scene are exchangeable: their joint distribution does not depend on their order. Common violations:

- frames of one video counted as independent scenes;
- new lighting, a new part batch or a worn tool;
- calibration on rendered images and use on real ones;
- thresholds tuned on the calibration scenes.

The guarantee is marginal: it holds on average over calibration sets and scenes, not for each part or view.

**A warning from the literature.** [A later method](https://arxiv.org/abs/2506.22720) propagates calibrated keypoint regions to the pose by linearisation (*text*). At a nominal 90 %, keypoint coverage on LineMOD Occlusion is 90.7 %, but the propagated regions cover only 83 % of translations and 78 % of rotations; for one object, rotation coverage is 1.5 %. Calibrate the quantity that the robot uses: the refined pose, not an intermediate one.

**Deciding experiment.** Hypothesis: the gate keeps its error rate where a fixed residual threshold does not. Baseline: that threshold on the same refined poses. Data: calibrate on one set of scenes; test on an exchangeable set, then on sets with shifted lighting and texture. Metric: coverage, accepted wrong poses, rejected good poses. Adopt if coverage agrees with `1−ε` within its binomial interval on the exchangeable set and accepted wrong poses fall.

## Runtimes usable from Rust

- [ort](https://github.com/pykeio/ort) wraps ONNX Runtime and is the first choice. Version 2 is still a release candidate, and it brings a native library.
- [tract](https://github.com/sonos/tract) loads ONNX in Rust, with Metal and CUDA backends. Try it for small detectors.

These entries come from repository pages. Fast-FoundationStereo documents export to a single ONNX file, and the FoundationPose TAO build ships ONNX networks; neither was converted or run here. The offline sidecar with frozen outputs remains the route until a proposer passes its deciding experiment.
