# From a desired twist to setpoints that an arm accepts

**Question.** A control law returns a twist. How does it become joint setpoints that respect all limits, at the rate of the robot, and that end in a smooth stop?

**How each source was read.** *Text*: method sections of the full text. *Page*: vendor or project page. Equations marked *derived* are ours.

| Source | Read |
|---|---|
| LIT-023 [Haviland, Corke 2021 (NEO)](https://doi.org/10.1109/LRA.2021.3056060) | Text ([preprint](https://arxiv.org/abs/2010.08686)) |
| LIT-058 [Heshmati-Alamdari et al. 2024](https://doi.org/10.1016/j.robot.2024.104813) | Text, barrier sections |
| LIT-025 [Berscheid, Kröger 2021 (Ruckig)](https://arxiv.org/abs/2105.04830) | Text; [project page](https://github.com/pantor/ruckig) |
| LIT-060 [Pham, Pham 2018 (TOPP-RA)](https://doi.org/10.1109/TRO.2018.2819195) | Text ([preprint](https://arxiv.org/abs/1707.07239)) |
| LIT-059 [Langella et al. 2026](https://arxiv.org/abs/2608.19740) | Text |

## The quadratic program

NEO adds a slack `δ` to the twist, so that limits win over tracking:

```text
min  ½ q̇ᵀ Λ_q q̇ + ½ δᵀ Λ_δ δ     s.t.  J q̇ + δ = ν ,   lower ≤ q̇ ≤ upper ,   A q̇ ≤ b
```

**Joint limits** (*derived*). Let `q̇_s ≥ 0` and `q̈_s` be the speed and acceleration commanded last, `h` the cycle, `a` and `j` the limits, and `d = q_max − q`. First the acceleration runs out, then the joint brakes with a jerk ramp:

```text
w  = max(q̈_s, 0) ,   v1 = q̇_s + w²/(2j) ,   d1 = max( d − v1 w/j , 0 ) ,   b = h + a/(2j)
q̇ ≤ min( v_max ,  q̇_s + a h ,  −a b + √(a² b² + 2 a d1) ) ,      q̇ ≥ max( −v_max ,  q̇_s − a h )
```

The other side is the same with signs changed. NEO's damper `ξ (d − d_s)/(d_i − d_s)` knows no acceleration limit.

**This row guides; it does not guarantee.** With `j → ∞`, and only if the robot executes the QP output exactly, the two bounds never conflict. With a jerk-limited state fed back they do: the speed cannot fall by `a h` in every cycle. The guarantee comes from a **stop test** in each cycle:

1. Compute the next setpoint, and the full stop that would follow it.
2. If that stop stays inside the position limits, send the setpoint.
3. If not, send the next step of the stop tested in the cycle before.

It holds by induction if the arm starts at rest inside, the limits do not change, the arm executes the setpoints, and the executed stop is the one that was tested.

*Check:* one joint at its upper limit, 10 rad/s², 4 ms, 100 random targets for each jerk limit.

| Worst overshoot, mrad | 5000 rad/s³ | 500 rad/s³ |
|---|---|---|
| Row without jerk; on conflict brake by `a h` | 44 | 486 |
| Row above; on conflict target speed 0 | 0.07 | 0.05 |
| The same with the stop test | 0 | 0 |

**View and workspace.** A barrier `b(x) ≥ 0` is kept by `ḃ + α b ≥ 0`. LIT-058 uses `(u − u_min)(u_max − u)` for a pixel. Two linear rows are simpler (*derived*), with `L_u` the row of the interaction matrix and `J_c` the camera Jacobian:

```text
 L_u J_c q̇ ≤ α (u_max − u) − ∂u/∂t ,     −L_u J_c q̇ ≤ α (u − u_min) + ∂u/∂t
−nᵀ J_p q̇ ≤ α (nᵀ p − d)                      plane nᵀ p ≥ d
```

**Keep the path.** A free slack bends the path at a limit. Split the twist into feed `ν_ff` and correction `ν_fb`, and add one variable `s` (*derived*): `J q̇ + δ = s ν_ff + ν_fb`, `0 ≤ s ≤ 1`, and the cost `½ w_s (1 − s)²`. The order of weights decides: **slack ≫ reward ≫ damping**. If a limit allows half the feed, slack to reward 100:1 gives `s` = 0.505 and keeps the path; 1:100 gives `s` = 0.995 and leaves it.

**Infeasible.** If the joint bounds of any joint conflict, do not solve: the target speed is zero for all joints, with a reason. If they do not, the joint rows form a box and, with `δ` free, a solution exists. View and workspace rows get their own slack with a weight above that of `δ`; if it is used beyond a tolerance, the command is a stop too. The stop test covers a plane only if it also checks the tool along the stop.

## Jerk: Ruckig

Ruckig computes a time-optimal motion from any state to a target state under limits on speed, acceleration and jerk, for all joints together. Its *velocity interface* takes a target speed only, which fits a stream of QP results.

- **It smooths; it does not check.** Its output lags the QP, so it can break a position or view row that the QP kept. Feed the QP with the state that Ruckig commanded last, and run the stop test on the output of Ruckig.
- **Position limits** are missing in the free C++ version. The Rust port `rsruckig` states its own implementation; it was not tested.
- **Waypoints** of the free C++ version use a cloud service. Do not use them.

**Ramped stop** (*derived*, from rest in acceleration). Speed `v`, limits `a` and `j`:

```text
T = v/a + a/j   if v ≥ a²/j ,   else   T = 2 √(v/j) ;     distance = v T / 2
```

At 1 rad/s, 10 rad/s² and 5000 rad/s³ this is 0.10 s and 0.051 rad. A synchronised stop keeps the direction in joint space, not the path of the tool.

## Known paths: TOPP-RA

On a path `q(s)` with `x = ṡ²` and `u = s̈`, limits become linear in `(u, x)`, and `x_{i+1} = x_i + 2 Δ_i u_i`.

1. Backward: from the end, compute for each grid point the interval of `x` from which the next interval can be reached. Each needs two small linear programs.
2. Forward: take the largest `u` that stays inside.

It needs the whole path and has no jerk limit; the authors state that the problem with jerk cannot be solved this way. It suits a taught path or an approach move, not a contour that the camera is still discovering.

## What servo interfaces expect

| Interface | Facts | Read |
|---|---|---|
| UR `servoj` | 500 Hz; look-ahead 0.03 to 0.2 s, default 0.1; gain 100 to 2000, default 300; short look-ahead or high gain can vibrate | [Page](https://www.universal-robots.com/articles/ur/programming/servoj-command/) |
| Franka FCI | 1 kHz; round trip and computation within 1 ms; joint limits checked by differencing the setpoints; 20 lost packets end the session | LIT-059, [Page](https://frankarobotics.github.io/docs/robot_specifications.html) |
| ABB EGM | about 250 Hz | search only; the manual was not readable |
| KUKA FRI | up to 1 kHz | search only |

**Jitter.** A robot that differences positions divides an error by `T³` for jerk. LIT-059 computes that a sample 4 µs late at 1 rad/s exceeds the jerk limits at 1 kHz. Setpoints must be computed on a fixed grid of time, never on the arrival of a thread.

**Rate matching (LIT-059).** From a source at rate `f_s` to a robot at `f_r`, a moving average over `N = ⌈f_r/f_s⌉` turns steps into ramps, at a delay of `(N−1)/2` robot cycles. The paper then sends

```text
q_s = q_d + T q̇_ext + λ (q_ext − q_d)          q_d: last setpoint the robot reports, λ = 0.001
```

If the source stalls, the setpoint drifts to the last target instead of jumping. The authors claim no formal guarantee.

**A missing command is not a stop.** That robot holds the last *acceleration* for a lost packet. So the host must act on the expiry time of a command, and the ramp has to be computed before it is needed.

## Comparison and choice

| Method | Position | Speed, acceleration | Jerk | View | Path kept |
|---|---|---|---|---|---|
| Damped least squares and clamping (today) | no | speed | no | separate governor | by scaling |
| **QP with braking row** | guides | yes | in the row | yes | with `s` |
| **Ruckig, velocity interface, with stop test** | yes | yes | yes | no | no |
| TOPP-RA | by the path | yes | no | no | yes |
| Hierarchical QP, MPC | yes | yes | possible | yes | yes |

**Choice.** QP first, Ruckig after it, then the stop test, at the rate of the host, with joint position and speed setpoints as output. The QP knows the acceleration and jerk limits so that the later stages rarely step in; the stop test carries the guarantee. TOPP-RA comes later, for taught paths. A hierarchical QP waits until two soft tasks really compete.

**Failure modes.** Singular poses (keep the damping as `Λ_q`); wrong depth in `L_u`; an arm that lags its setpoints; limits taken from a data sheet for another payload.

## Licences and gaps

- Ruckig, [`rsruckig`](https://github.com/petrikosk/rsruckig) and TOPP-RA are MIT; the solver [Clarabel](https://github.com/oxfordcontrol/Clarabel.rs) is Apache-2.0.
- Not verified: run time of the QP in Rust, quality of `rsruckig`, and the delay of any real arm.
- This is no safety function. Rated limits belong in the controller of the robot.
