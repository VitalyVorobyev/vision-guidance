# Tracking a known part and registering it in a point cloud

**Question.** Which measurements besides model edges make tracking of a CAD part reliable, and how does a pose start from a depth image?

**How each source was read.** *Text*: method sections of the full text. *Abstract*: abstract only. Equations marked *derived* are ours.

| Source | Read |
|---|---|
| LIT-062 [Stoiber et al. 2022 (ICG)](https://doi.org/10.1109/CVPR52688.2022.00673) | Text ([preprint](https://arxiv.org/abs/2203.05334)) |
| LIT-061 [Stoiber et al. 2022 (SRT3D)](https://doi.org/10.1007/s11263-022-01579-8) | Text, model and limits ([preprint](https://arxiv.org/abs/2110.12715)) |
| LIT-066 [Vidal et al. 2018](https://doi.org/10.3390/s18082678) | Text, method |
| LIT-067 [Yang et al. 2021 (TEASER)](https://doi.org/10.1109/TRO.2020.3033695) | Text, formulation ([preprint](https://arxiv.org/abs/2001.07715)) |
| LIT-063 [Stoiber et al. 2022 (multi-body)](https://arxiv.org/abs/2208.01502), LIT-064 [Drummond, Cipolla 2002](https://doi.org/10.1109/TPAMI.2002.1017620), LIT-065 [Drost et al. 2010](https://doi.org/10.1109/CVPR.2010.5540108) | Abstract |
| LIT-068 [Koide 2024 (small_gicp)](https://doi.org/10.21105/joss.06948) | Record |

## One optimiser for all measurements

Each modality `m` gives a gradient `g_m` and a Hessian `H_m` of its log-probability for a small motion `θ = (θ_r, θ_t)` of the part. ICG adds them and takes a regularised Newton step:

```text
θ = ( −H + diag(λ_r I, λ_t I) )⁻¹ g ,    g = Σ g_m ,  H = Σ H_m
T ← T · [ exp[θ_r]×  θ_t ; 0 1 ]
```

`λ` pulls towards the last pose where data say nothing. Two consequences (*derived*):

- **Covariance comes from `−H` without `λ`.** With `λ`, a direction without data looks measured.
- **A small eigenvalue of `−H`** marks an unobserved direction, such as the turn of a round part. It is reported per degree of freedom.

**Edges** (*derived*, the idea of LIT-064). Project a model edge point `X` to `x`, search along the image normal `n`, and find the edge at distance `e` with sigma `σ`:

```text
a = nᵀ ∂π/∂X · R [ −[X]×  I ] ,    g = Σ aᵀ e / σ² ,    −H = Σ aᵀ a / σ²
```

**Region (SRT3D, ICG).** Lines cross the projected outline. Colour histograms of part and background give `p_f`, `p_b` for each segment `r` of a line. With `d(θ)` the distance from the line's centre to the predicted outline:

```text
p(d) ∝ Π_r [ h_f(r − d) p_f(r) + h_b(r − d) p_b(r) ] ,    h_f,b(x) = ½ ∓ α_h tanh( x / (2 s_h) )
```

`g` and `H` follow from the first and second derivative of `log p(d)` by the chain rule. Outline points come from views of the model rendered in advance, so no rendering is needed while tracking. Histograms are updated after each frame.

**Depth (ICG).** Project a surface point `X` with normal `N` (model frame), take the nearest measured point `P` in a window, reject it beyond a limit, and use the distance to the plane:

```text
e = Nᵀ (X − P) ,    σ = Z · σ_d ,    a = [ (P × N)ᵀ  Nᵀ ] ,    g = −Σ aᵀ e / σ² ,  −H = Σ aᵀ a / σ²
```

`P` is in the model frame as well, and `Z` is its depth in metres.

**What ICG shows and does not show.** It reports 1.3 ms per frame on one CPU core, and mean RMS errors of 0.04 mm and 0.04° on a simulated RGB-D dataset. That is not evidence for real metal parts. Its stated limits: a rigid part with a known model, a part that differs from the background, usable depth, small motion between frames, and no similar view nearby.

**Critical read for this library.**

- Region needs *colour contrast*. Grey metal on a grey table gives little, and reflections change the histograms.
- Edge and region use the same pixels at the outline. Adding both as independent makes the covariance too small. One has to be down-weighted, or the sum checked by NEES.

## Starting from a depth image

**Point pair features (LIT-065, 066).** For two points with normals and `d = m2 − m1`:

```text
F = ( ‖d‖ , ∠(n1, d) , ∠(n2, d) , ∠(n1, n2) )
```

1. Offline: reduce the model to a grid, quantise `F` of all pairs, and store pair and angle `α_m` in a hash table.
2. Take some scene points as reference. Pair each with its neighbours within the size of the part.
3. `T_s` and `T_m` move the reference point to the origin and its normal to the X axis. With `(x, y, z)` the second point after that move, its azimuth is `atan2(z, y)`: `α_s` for the scene pair, `α_m` for the model pair. Each match votes for a model point and the turn `α = α_s − α_m`.
4. The peak gives a pose: `T = T_s⁻¹ R_x(α) T_m`.
5. Cluster poses, refine the best ones by ICP, and verify them by rendering.

**ICP** is the depth term above with a fixed model. It only refines: it needs a start inside the basin.

**TEASER** solves registration with many wrong correspondences. For a known scale:

1. Form differences `a_ij = a_j − a_i`, `b_ij = b_j − b_i`. They do not depend on translation.
2. Keep a pair if `| ‖b_ij‖ − ‖a_ij‖ | ≤ β_i + β_j`, with `β` the largest noise of an inlier.
3. The largest clique of points that are consistent in pairs is the inlier set.
4. Solve rotation with a truncated cost, then translation for each axis by voting.

It needs correspondences first, which smooth machined parts seldom give.

## Comparison and choice

| Method | Start | Needs | Role |
|---|---|---|---|
| **Edges** | near pose | sharp model edges | **stays the base** |
| **Depth, point to plane** | near pose | depth image | **first addition** |
| Region | near pose | colour contrast | second addition, optional per part |
| **Point pair features** | none | normals, varied shape | **start from depth** |
| TEASER | none | correspondences | reference; steps 1 to 3 are a useful filter |
| GICP | near pose | two clouds | baseline |

**Choice.** Extend the existing edge tracker to a sum of `g` and `H`, with depth before region. Depth constrains what an outline leaves open, above all distance and tilt, and its errors are independent of the edges. Region is added where a part has contrast, and must show a gain over edges alone.

**Failure modes.** Symmetric parts; flat parts for point pairs; missing or wrong depth on shiny metal, which is biased and not only noisy; a start outside the basin. Each accepted start needs the check against rival poses.

## Licences and gaps

- [M3T](https://github.com/DLR-RM/3DObjectTracking), the current code of the ICG group, is MIT; so are [TEASER++](https://github.com/MIT-SPARK/TEASER-plusplus) and [small_gicp](https://github.com/koide3/small_gicp). ViSP is GPL-2.0: compare, do not port.
- **Patents were not checked**, neither for point pair features nor for shape-based matching.
- Not verified: any of these on reflective industrial parts.
