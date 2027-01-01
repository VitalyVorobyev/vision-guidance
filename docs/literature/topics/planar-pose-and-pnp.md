# Pose from known points: planar targets and general PnP

**Question.** Given points of a known part or target and their pixels, what is the pose, how certain is it, and is there a second pose that fits as well?

**How each source was read.** *Text*: method sections of the full text. *Record*: title and bibliographic data. Equations marked *derived* are ours. IPPE and SQPnP as written below were run on one noise-free example each and returned the true pose to machine precision.

| Source | Read |
|---|---|
| LIT-047 [Collins, Bartoli 2014 (IPPE)](https://doi.org/10.1007/s11263-014-0725-5) | Text (authors' copy) |
| LIT-048 [Terzakis, Lourakis 2020 (SQPnP)](https://doi.org/10.1007/978-3-030-58452-8_28) | Text, without the supplement with the proofs |
| LIT-049 [Vakhitov et al. 2021](https://doi.org/10.1109/CVPR46437.2021.00463) | Searched in the [full text](https://arxiv.org/abs/2107.03890), not read end to end |
| LIT-050 [Schweighofer, Pinz 2006](https://doi.org/10.1109/TPAMI.2006.252) | Record |

## Why planar targets are special

For a small or distant planar target, two poses give nearly the same image. They are mirror images of the target plane about a plane perpendicular to the line of sight (LIT-047, theorem 4). With noise the wrong one can have the smaller residual. A solver that returns one pose hides this, and a local refinement stays in the basin where it starts.

## IPPE: both poses in closed form

Input: model points `u_i` on the plane `Z = 0`, centred so that `Σ u_i = 0`, and normalised undistorted image points `q_i`.

1. Fit the homography `H` from `u` to `q` and scale it to `H33 = 1`.
2. `v = (H13, H23)` is the image of the centre, and `J` the Jacobian there:

   ```text
   J = [ H11 − H31 H13   H12 − H32 H13 ]
       [ H21 − H31 H23   H22 − H32 H23 ]
   ```
3. `R_v` is the smallest rotation that turns the Z axis to `(v, 1)`. `B` is the left 2×2 block of `[I | −v] R_v`.
4. `A = B⁻¹ J`, `γ` = largest singular value of `A`, `R22 = A / γ`.
5. Find `b` with `b bᵀ = I − R22ᵀ R22`. Its sign is free: **this is the ambiguity**.
6. For `+b` and `−b`, stack `[R22; ±bᵀ]` to two columns, take their cross product as the third, and multiply by `R_v` from the left.
7. For each rotation, translation is a linear least-squares problem. With `P_i = R (u_i, 0)` and `q_i = (x, y)` (*derived*):

   ```text
   t_x − x t_z = x P_z − P_x ,    t_y − y t_z = y P_z − P_y
   ```

The only degenerate case is `J = 0`, a plane that is infinitely far away.

## SQPnP: any arrangement of points

With `r` the rows of `R` in one vector, `R M_i = A_i r`, and `m_i = (x, y, 1)`:

```text
Q_i = (m_i 1zᵀ − I)ᵀ (m_i 1zᵀ − I)
t   = P r ,   P = −(Σ Q_i)⁻¹ Σ Q_i A_i
Ω   = Σ (A_i + P)ᵀ Q_i (A_i + P)        minimise rᵀ Ω r subject to R ∈ SO(3)
```

1. Take the eigenvectors of `Ω`, smallest eigenvalue first. For each `e`, start from the rotations nearest to `+√3 e` and `−√3 e`.
2. From each start, solve repeatedly, with the six orthonormality constraints `h` and their Jacobian `H_r`:

   ```text
   [ Ω   H_rᵀ ] [ δ ]   [ −Ω r  ]
   [ H_r  0   ] [ λ ] = [ −h(r) ]        r ← r + δ
   ```

   It stops at `‖δ‖ < 1e-5` or after 15 steps.
3. Go on to the next eigenvector until the best cost is below three times the next eigenvalue.
4. Reject solutions with points behind the camera.

The cost is an error in space, not in pixels, and weights all points alike. It is a start for refinement, not the final estimate. The original method returns a list of minima, so a planar target can be handled too, but it does not promise to return the second pose.

## Refinement, covariance and decision

All of this section is *derived*.

Refine **each** candidate on pixel residuals `e_i` with their covariances `C_i`:

```text
χ² = Σ e_iᵀ C_i⁻¹ e_i ,     Σ_pose = (Σ J_iᵀ C_i⁻¹ J_i)⁻¹
```

`Σ_pose` describes one basin only. It says nothing about the other pose, so a small covariance is no proof of a unique pose.

With equal prior probability and Gaussian noise, the odds of the better pose are `exp(Δ/2)`, with `Δ = χ²_2 − χ²_1`. Odds of 1000 to 1 need `Δ > 13.8`. Real pixel errors are correlated along an edge, which makes `Δ` too large. The limit must therefore be set from simulated and recorded frames, not from this formula alone.

If one frame does not decide:

- **Move.** Carry both poses to the base frame. For a part at rest the right one stays put and the mirrored one moves with the camera. Add `Δ` over views that differ; frames from one place repeat the same error.
- **Use a second camera**, or any measured point off the plane.
- **Use knowledge that is stated**, such as a part lying on the table. This is a prior and has to appear in the result as one.

Until then the observation is *ambiguous*, and a tilt must not steer the robot.

## Comparison and choice

| Method | Points | Second planar pose | Weights | Role |
|---|---|---|---|---|
| Homography decomposition (upstream) | 4 or more, planar | no | no | replaced for targets |
| DLT, P3P, EPnP (upstream) | 6, 3, 4 or more | P3P returns several | no | P3P inside RANSAC |
| **IPPE** | 4 or more, planar | **always** | no | **fiducials, flat parts** |
| **SQPnP** | 3 or more, any | not promised | no | **general start** |
| EPnPU (LIT-049) | points and lines | no | yes | not needed: refinement has the weights |

**Choice.** IPPE for planar sets and SQPnP for all others, each followed by weighted refinement. The return type is a list of candidates with `χ²` and covariance, never a bare pose. Both belong in the geometry library upstream; the rule for ambiguity belongs here, because it uses time and a second camera.

**Failure modes.** Wrong correspondences (neither method is robust, so RANSAC comes first); uncorrected distortion; points almost in one plane, where a general solver has two near-equal minima as well; symmetric targets; centres of circles, whose projection is not the centre of the ellipse.

## Licences and gaps

- Reference code: [IPPE](https://github.com/tobycollins/IPPE) and [SQPnP](https://github.com/terzakig/sqpnp) are BSD-3-Clause. [EPnPU](https://github.com/alexandervakhitov/uncertain-pnp) is GPL-3.0: do not port it.
- Not verified: the proofs of SQPnP, behaviour of both methods under noise, and speed in Rust.
- No source was found that gives a tested rule for `Δ` with correlated edge errors. It needs an experiment here.
