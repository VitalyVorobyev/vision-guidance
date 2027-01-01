# Calibration: hand-eye, robot world, tool point, laser plane, time offset

**Question.** Which constants join camera, robot, tool and laser, how are they estimated, and how large is the error that remains?

**How each source was read.** *Text*: the method and results sections of the full text. *Abstract*: abstract only. *Record*: bibliographic record only. Equations marked *derived* are ours.

| Source | Read |
|---|---|
| LIT-039 [Ulrich, Hillemann 2024](https://doi.org/10.1109/TRO.2023.3330609) | Text (accepted manuscript) |
| LIT-040 [Nguyen, Pham 2017](https://arxiv.org/abs/1706.03498) | Text |
| LIT-044 [Pavlovčič et al. 2021](https://doi.org/10.3390/s21041037) | Text |
| LIT-045 [Yang et al. 2025](https://doi.org/10.1109/LRA.2025.3630038) | Text ([preprint](https://arxiv.org/abs/2509.12928)) |
| LIT-046 [Franzese et al. 2026](https://doi.org/10.1038/s44172-026-00633-4) | Text of the [2025 preprint](https://arxiv.org/abs/2503.12584); the journal version may differ |
| LIT-041 [Tsai, Lenz 1989](https://doi.org/10.1109/70.34770), LIT-042 [Daniilidis 1999](https://doi.org/10.1177/02783649922066213), LIT-043 [Tabb, Ahmad Yousef 2017](https://doi.org/10.1007/s00138-017-0841-7) | Record |

## Hand-eye and robot world

Two views of a fixed board give `A X = X B`, with `A` from the robot, `B` from the camera and `X` the hand-eye pose. A linear solution starts the refinement. The refinement should minimise image residuals, because pixels have a known noise.

**Robot poses as uncertain observations (LIT-039).** Each robot pose `T_j` is an unknown and an observation at the same time:

```text
min  Σ_jk ‖p_jk − π(X, T_j, W, P_k)‖² / σ_i²  +  Σ_j (T_j − T̂_j)ᵀ diag(σ_a², σ_t²)⁻¹ (T_j − T̂_j)
```

`W` is the board in the base, `T̂_j` the pose from the controller, and the difference stands for three angles and three translations. The steps are:

1. Start from a linear hand-eye solution.
2. Solve by Gauss-Newton with residuals `v`, weights `P` and Jacobian `A`.
3. Compute the redundancy `R = I − A (AᵀPA)⁻¹ AᵀP`.
4. For image, angle and translation groups `g`, set `σ_g² ← σ_g² · (v_gᵀ P_g v_g) / Σ_{i∈g} R_ii`.
5. Repeat from step 2 until the factors are close to 1, typically 3 to 5 times.
6. `(AᵀPA)⁻¹` is the joint covariance of hand-eye, board and camera.

On a small collaborative arm with 25 poses the paper estimates 0.093 mm and 0.029° of robot noise, against a stated repeatability of 0.03 mm.

**Critical read.** The reprojection error is 0.19 px with the corrected robot poses and 0.77 px with the original ones. A controller reports the original ones at run time. So the small value must never be quoted as the accuracy of guidance. The noise model is also independent per pose, while a wrong joint zero is a smooth function of the joints.

**Covariance of `X` alone (LIT-040).** With `α = log R_A` and `β = log R_B`, rotation obeys `α = R β`, and translation `(R_A − I) t = R t_B − t_A`. The covariance of the right side is

```text
Σ_q = Σ_tA + R Σ_tB Rᵀ + [R t_B]× Σ_R [R t_B]×ᵀ
```

It is a useful independent check. It treats rotation and translation separately and assumes independent motions.

## Tool point

*Derived.* Touch one fixed point `c` with the tip `p` from `N` orientations: `R_i p + t_i = c`, or

```text
[R_i  −I] [p; c] = −t_i ,   Σ = s² (MᵀM)⁻¹ ,   s² = rᵀr / (3N − 6)
```

`M` stacks the left sides. Two orientations leave the point free along their relative axis, so at least three with different axes are needed. The residual `s` does not show an error that is the same in every orientation. This gives the position of the tip, not its direction.

## Laser plane

A pixel ray `d` meets the plane `n · X + o = 0` at `X = −o d / (n · d)` (*derived*). Its sensitivity is in the [appendix of ADR 0021](../../dev/adr/0021-appendix.md#h-and-g-per-source).

LIT-044 scans a milled plate with round channels and optimises 24 parameters together: 12 intrinsic, 6 hand-eye, 6 for the plate. The cost is the deviation between the measured and the known surface, so calibration uses the same stripe detector as the work. Repeated calibrations on an arm spread by less than 0.105 mm. This is a spread between plate and measurement, not an accuracy. Some parameters are strongly correlated, so single sigmas mislead.

## Time offset

LIT-045 assumes that an image received at `t` shows the robot at `t − t_d`:

```text
P_base = R(t − t_d) (R_X P_cam + p_X) + p(t − t_d) ,   residual = (P_base − P0) × v
```

`v` is the unit direction of a straight weld and `P0` a point on it. Unknown are `t_d`, the hand-eye pose and the line. Levenberg-Marquardt solves them together, with poses interpolated between robot samples.

- `∂P_base/∂t_d` is minus the velocity of the point. Motion **along** the line gives no information on `t_d` (*derived*).
- The paper requires a changing velocity and uses an S-shaped path.
- It reports `t_d` = 17.7 ms with an error below 1 ms, hand-eye translation within 0.20 mm, and a weld RMSE of 0.17 mm.

Any straight edge can replace the weld. The same residual works for a camera edge if depth is known.

## Robot error

LIT-046 puts a ball at the flange into two sockets at a known distance `d` and turns the arm around them. With kinematic parameters `Θ` and predicted ball centres of mean `μ_k` and covariance `Σ_k`:

```text
J(Θ) = (N0 tr Σ0 + N1 tr Σ1) / (N0 + N1) + (‖μ1 − μ0‖ − d)² + λ ‖Θ − Θ_nominal‖²
```

On held-out data the mean error is 0.24 to 0.35 mm for five seven-axis arms (from 0.8 to 10.6 mm) and 2.7 mm for a low-cost six-axis arm. The reference is the tool itself, not an external instrument. The method needs an arm that can be moved by hand, and a controller that accepts a changed model or corrected joints.

## Comparison and choice

| Method | Robot noise | Covariance | Artefact | Use here |
|---|---|---|---|---|
| Linear hand-eye (LIT-041, 042) | no | no | board | starting value |
| Iterative robot world (LIT-043) | no | not checked | board | baseline |
| **Uncertain robot (LIT-039)** | estimated | joint | board or texture | **default** |
| **Line scan (LIT-045)** | no | from the normal matrix | straight edge | **time offset; check of the laser** |
| Channel plate (LIT-044) | no | by repetition | milled plate | optional |
| Two sockets (LIT-046) | replaces the model | no | printed tool | outside the library |

The library **consumes** calibration: a labelled joint covariance ([ADR 0021](../../dev/adr/0021-constant-calibration-error.md)) and a time offset with its sigma. Solvers belong in the calibration library upstream. This repository adds the check: observe one fixed feature from new poses, and compare the spread in the base frame with the declared covariance.

**Failure modes.** Turns about one axis only; a small range of depth; calibration far from the work area; a moving board; robot and camera on different clocks; a residual of the calibration views taken for accuracy.

## Licences and gaps

- LIT-045 says that its code and data are open; the licence was not checked. The method needs no foreign code.
- Not verified: accuracy of any collaborative arm against a laser tracker. No number for it may be quoted from this page.
- No recent work on tool-point calibration was found that changes the linear method above.
