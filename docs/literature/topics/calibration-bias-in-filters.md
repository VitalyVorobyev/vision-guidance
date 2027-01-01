# Constant calibration error, correlation and late data in filters

**Question.** A hand-eye error is the same in every frame. How does a filter report it honestly, and how does it use a measurement that arrives late?

[ADR 0021](../../dev/adr/0021-constant-calibration-error.md) decides the first part and stays in force: the filter sees frame noise only, and the calibration part is added at the output. This page gives the methods behind it and its edge.

**How each source was read.** *Text*: relevant sections of the full text. *Abstract*: abstract only. Equations marked *derived* are ours.

| Source | Read |
|---|---|
| LIT-051 [Zanetti, D'Souza 2013](https://doi.org/10.1007/s40295-015-0068-7) | Text ([manuscript](https://sites.utexas.edu/near/files/2017/04/Numerical_Consider_rz_5_16_13.pdf)), filter sections |
| LIT-052 [Mangelson et al. 2020](https://doi.org/10.1109/TRO.2020.2994457) | Text ([preprint](https://arxiv.org/abs/1906.07795)), composition and relative pose |
| LIT-053 [Chen et al. 2018](https://doi.org/10.23919/ICIF.2018.8454982) | Text ([preprint](https://arxiv.org/abs/1807.08855)), consistency sections |
| LIT-057 [Nobar et al. 2026](https://arxiv.org/abs/2611.19318) | Text, filter and controller |
| LIT-054 [Bar-Shalom 2002](https://doi.org/10.1109/TAES.2002.1039398), LIT-055 [Larsen et al. 1998](https://doi.org/10.1109/CDC.1998.761918), LIT-056 [Li, Mourikis 2014](https://doi.org/10.1177/0278364913515286) | Abstract |

## Three ways to carry a constant error

The state is `s`, the constant calibration error `p` with covariance `Σ_cal`, and the measurement `y = H_s s + H_p p + η`, with `η` of covariance `R`. Prediction uses `F` and `Q`. Errors are truth minus estimate. ADR 0021 defines its `H` for that error, so for the pose `H = −H_p`, and zero for the velocity.

**A. Output addition.** Run the filter on `R` alone, then report `Σ_filter + H Σ_cal Hᵀ`, with `H` at the last fused capture. This is exact if the whole estimate carries the same error, which holds for a short memory or a constant `H`.

**A′. Output addition with an accumulated sensitivity** (*derived*). The gain `K` stays that of the filter. Only the way `p` enters the estimate is followed:

```text
predict:  S ← F S
update:   S ← (I − K H_s) S − K H_p
report:   Σ_abs = Σ_filter + S Σ_cal Sᵀ
```

**Start.** A filter that starts or restarts from a measurement, as the SE(3) filter here does, begins with `S = [−H_p; 0]`, for pose and velocity, at *every* start. `S = 0` is right only for a start that does not depend on `p`; otherwise the first reports are far too certain. Form B likewise starts with `P_sp = [−H_p Σ_cal; 0]` and adds `H_p Σ_cal H_pᵀ` to the pose block of `P_ss`. For a linear filter with the right noise, this is the exact covariance of the error for any memory and any turn of the camera. It changes no estimate and no command. With `H_s = I`, constant `H_p` and a pose-only state, `S` tends to `−H_p`, which is form A.

**B. Schmidt-Kalman (LIT-051).** The filter also keeps the cross-covariance `P_sp` and uses it in the gain. `p` itself is never estimated:

```text
W    = H_s P_ss H_sᵀ + H_s P_sp H_pᵀ + H_p P_spᵀ H_sᵀ + H_p Σ_cal H_pᵀ + R
K    = (P_ss H_sᵀ + P_sp H_pᵀ) W⁻¹
P_ss ← P_ss − K (H_s P_ss + H_p P_spᵀ) − (·)ᵀ + K W Kᵀ
P_sp ← P_sp − K (H_s P_sp + H_p Σ_cal) ,     predict: P_sp ← F P_sp
```

`(·)ᵀ` is the transpose of the term before it. The short form `P = (I − K H) P` fails for the joint matrix, because the gain of `p` is set to zero. For `P_ss` alone `P_ss − K (H_s P_ss + H_p P_spᵀ)` is exact, since `K` is optimal for `s`; the long form is safer numerically. The paper also warns that the order of sequential updates matters for nonlinear measurements.

**Check.** A linear example with 40,000 draws: one axis, constant-velocity filter, gain 0.32 (memory 3 frames), 30 frames per second, 0.3 mm noise, and a bias of two components, 2 mm each, that turns at 60°/s. The expected NEES for position and velocity is 2. Filter alone: 264. Form A: 4.1. Form A′: 2.0. Schmidt: 2.0. The position errors of A′ and B differ by 1 %.

The excess of form A is almost all in the *velocity*, to which it assigns no calibration part. On position alone form A scores 1.03 of 1, and about 1.2 with a memory of 7 frames. That agrees with the limit of three frames in ADR 0021, which is about the pose. The example checks the equations; it is not a result for the follower.

## Which one, where

| | A | A′ | B Schmidt | `p` as a state |
|---|---|---|---|---|
| Changes the command | no | no | yes | yes |
| Consistent with long memory and turning camera | no | yes | yes | only if `p` is observable |
| Several sensors with their own `Σ_cal` | no | yes | yes, and weights them correctly | as above |
| Extra state | none | `S` | `P_sp` | 6 to 12 states |

**Choice.** Keep the decision of ADR 0021: no calibration error in the gain. Where its stated limit of three frames is reached, try A′ first. It removes the limit on *consistency* without a new control behaviour. It needs its own check on SE(3), where `F`, `H_s` and `H_p` are linearised.

**Where a Schmidt filter would still be right:**

- **The absolute pose is the product**, not the relative motion: a survey from a turning camera with long memory. The ADR measured 3.2 mm against 3.9 mm for that case.
- **Two sensors with different calibration errors** measure one state, such as a wrist and a fixed camera. Only a filter that knows both errors weights them correctly.
- **The gate against outliers.** A sensor that joins later sees a jump of the size of both calibration errors. The gate has to use `W`, not `H_s P Hᵀ + R`, or it rejects good data.

## Correlated pose errors

Poses that share a calibration are correlated. For `T_ik = T_ij T_jk` with errors on the left, and `Ad` the adjoint of `T_ij` (LIT-052, second order):

```text
Σ_ik = Σ_ij + Ad Σ_jk Adᵀ + Σ_ij,jk Adᵀ + Ad Σ_ij,jkᵀ
```

For a relative pose `T_jk = T_ij⁻¹ T_ik`, with `Ad` of `T_ij⁻¹` (*derived*):

```text
Σ_jk = Ad (Σ_ij + Σ_ik − Σ_ij,ik − Σ_ij,ikᵀ) Adᵀ
```

The shared part cancels in the second case. Leaving out the cross terms makes a sum too certain and a difference too uncertain if the correlation is positive. So tool and part seen by one camera need the joint matrix, not two sigmas.

## Consistency tests

- `NEES = eᵀ P⁻¹ e` needs the truth and is for simulation. `NIS = νᵀ W⁻¹ ν` needs only the innovation and also works on recordings (LIT-053).
- For `N` independent runs and `n` values, `N` times the mean NEES follows `χ²` with `N n` degrees of freedom. Steps of one run are not independent.
- **NIS does not see a constant calibration error** that the filter has absorbed: the innovations are small while the absolute pose is wrong (*derived*). A passed NIS test supports `Σ_filter` only.

## Late and out-of-order measurements

| Method | Steps | Use |
|---|---|---|
| **Buffer and replay** | store states, inputs and measurements; correct at the capture time; predict forward again | **reference and default** |
| Extrapolated measurement (LIT-055) | move the measurement to now and adapt the gain | only if replay is too slow |
| Exact out-of-sequence update (LIT-054) | one step back with the correlation of the process noise | the same |

Replay in the order of capture gives the same result as a filter without delay, at the cost of a few extra steps (*derived*). `S` or `P_sp` must be stored too. LIT-057 uses this form, with delays of 70 to 150 ms in its simulated training, but does not describe how the covariance is propagated. The buffer must cover the largest accepted delay; older data are refused with a reason. An unknown *offset* is a calibration error: LIT-056 adds it as a state, and [the calibration page](handeye-tcp-laser-calibration.md#time-offset) estimates it offline.

## Licences and gaps

- No code is taken from any source.
- Not read: the exact algorithms of LIT-054 and LIT-055. Read them before implementing either.
- Not tested: A′ and B on the SE(3) filter of this repository.
