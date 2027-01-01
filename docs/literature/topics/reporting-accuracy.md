# Reporting accuracy and uncertainty

**Question.** Which numbers may the library and its book report, by which definitions, and which standards may be named?

**How each source was read.** *Text*: the clauses used here. *Sample*: public preview of a standard. *Page*: page of the publisher. Equations marked *derived* are ours.

| Source | Read |
|---|---|
| LIT-073 [GUM, JCGM 100:2008](https://www.bipm.org/en/committees/jc/jcgm/publications) | Text, clauses 3.2, 5 and 6 |
| [JCGM 101:2008](https://www.bipm.org/en/committees/jc/jcgm/publications), Monte Carlo | Text, searched |
| LIT-074 [ISO 9283](https://www.iso.org/standard/22244.html) | Sample of the 1990 edition, clauses 1 to 6; the 1998 edition was not read |
| [ASTM E2919-22](https://store.astm.org/e2919-22.html), [ASTM E3064-16](https://store.astm.org/e3064-16.html) | Page |

## Uncertainty of a measurement (GUM)

1. State the quantity, for example "position of the hole in the base frame".
2. Correct each known systematic effect, and keep the uncertainty of the correction.
3. Combine all standard uncertainties with their covariances:

   ```text
   u_c²(y) = Σ_i Σ_j (∂f/∂x_i)(∂f/∂x_j) u(x_i, x_j)        in matrix form  Σ_y = J Σ_x Jᵀ
   ```
4. For an interval, report `U = k · u_c` **and** state `k`.

[ADR 0021](../../dev/adr/0021-constant-calibration-error.md) is this rule applied to guidance: `Σ_filter` and the calibration part are two terms of one budget, reported separately.

**Coverage depends on dimension** (*derived*, from the normal distribution). `k = 2` covers about 95 % of a single coordinate. The radius that contains 95 % of a 3D position error with equal sigma is 2.8 sigma, and the 95 % limit of `χ²` with six degrees of freedom is 12.6, or 3.5 sigma. A report has to say whether an interval is per axis or for the whole position.

**When linearisation fails** use Monte Carlo (JCGM 101): draw the inputs from their joint distribution, run the full model, and take the interval from the sorted results. The guide says that a million draws can often be expected to give a 95 % interval to one or two digits, and describes an adaptive number. Two candidate poses need this, or a separate statement for each; one covariance cannot describe them.

## Measures for robots (ISO 9283)

`p_c` is the commanded position, `p_j` the attained ones, and `p̄` their mean.

| Symbol | Meaning | Formula | Support |
|---|---|---|---|
| AP | pose accuracy | `‖p̄ − p_c‖` | definition as distance to the mean; secondary source |
| RP | pose repeatability | `l̄ + 3 S_l`, with `l_j = ‖p_j − p̄‖` and `S_l` its standard deviation | quoted in [arXiv 2010.05247](https://arxiv.org/abs/2010.05247) |
| AT, RT | path accuracy and repeatability | not given here | name only |
| CR, CO | cornering round-off and overshoot | not given here | name only |

The sample also says that the uncertainty of the measuring system must not exceed 25 % of the measured quantity, and that path tests use 100, 50 and 10 % of the rated path speed.

Consequences:

- **Repeatability is not accuracy.** A data sheet of an arm states RP. Guidance with an external camera depends on AP and on hand-eye, which are usually larger. With a wrist camera, hand-eye and robot errors cancel only if the goal is a pose of *that camera* relative to the part, and the error does not change over the filter's memory ([ADR 0021](../../dev/adr/0021-constant-calibration-error.md), "Which part to use"). For a tool on the flange the hand-eye and tool-point errors stay in the result.
- **Do not write "according to ISO 9283"** for a simulation or an informal test. Write the definition, such as "95th percentile of the distance from tip to edge".

## Standards that may be named

| Document | Topic | State found |
|---|---|---|
| ASTM E2919-22 | static pose measurement, 6 degrees of freedom | active |
| ASTM E3064-16 | optical tracking | **withdrawn 2025, no replacement** |
| VDI/VDE 2634 parts 2 and 3 | optical 3D systems with area scanning | **withdrawn**; DIN EN ISO 10360-13 recommended instead (search only) |
| ISO 10218-1 and -2:2025 | robot safety; now includes the content of ISO/TS 15066 | current (secondary sources) |

A withdrawn document may be cited as the origin of a method, not as a requirement. The library claims conformity with none of these.

## What each result reports

These rules are ours and add to the [contract for a task](../../dev/adr/0024-task-contract.md).

1. **Quantity and frame**: what is compared with what, and at which time.
2. **Reference**: where the truth comes from, and its own uncertainty. A residual of the data used in the fit is not an accuracy.
3. **Distribution**: median, 95th percentile and maximum, not only a mean. Give the number of *independent* runs; frames of one run are correlated.
4. **Bias and scatter apart**, so that a calibration error is not hidden by many samples.
5. **Failures**: runs that stopped or refused, counted over all runs, and the rate of silent errors. Accuracy over successful runs alone is misleading without them.
6. **Interval for each rate.** With no failure in `n` independent runs, the upper 95 % limit is `1 − 0.05^(1/n)`, about `3/n` (*derived*): 3 % for 100 runs.
7. **Consistency**: share of errors inside the stated 95 % region, or NEES, with its interval ([methods](calibration-bias-in-filters.md#consistency-tests)).
8. **Conditions**: simulation or measurement, speed, light, delay, and calibration sigmas.

## Comparison and choice

| Question | Measure | Use |
|---|---|---|
| How sure is this pose? | `Σ_filter`, calibration part, `k` | **every output** |
| Is the stated sigma honest? | coverage, NEES | **every study** |
| How close does the tool come? | percentile of the distance | **every task** |
| How good is the arm? | AP, RP | quoted from a measurement of that arm |
| How good is a detector? | recall at an error limit | proposers only |

**Choice.** GUM terms for uncertainty, percentiles with intervals for tasks, and ISO 9283 symbols only for a real test of an arm made with the full standard at hand.

**Failure modes.** A sum reported without its parts; a sigma of zero that means "unknown"; a tolerance chosen after the result; a comparison with a reference that shares the same hand-eye.

## Gaps

- The text of ISO 9283:1998, its formulas for AT, RT, CR and CO, and its current status were not verified.
- **No open measurement of a common collaborative arm against a laser tracker, with full ISO 9283 tables, was found.** The book must not state a typical accuracy.
