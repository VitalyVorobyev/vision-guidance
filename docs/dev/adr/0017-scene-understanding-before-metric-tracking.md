# ADR 0017: Scene Understanding Before Metric Tracking (`G7`, `U1`, `U2`)

- **Date:** 2026-12-08
- **Status:** Accepted
- **Related Items:** roadmap track 3 (`U1`–`U5`), `F26` (G7), `F27` (learned 6D-pose proposer), `F5` (identity check), ADR 0002 (truth isolation), ADR 0008 (fidelity tiers; rule 4), ADR 0010 (offline learned-prior protocol), ADR 0015 (simulation loop core), ADR 0016 (G7 object model, tracking and following)

## Context

G7 (ADR 0016) detects, tracks and follows a CAD-known 3D workpiece. Its cold start assumes
that the target is the only part in view and lies within ±40 mm of a known station: the
chamfer detector searches a small window and the dense verifier checks the fit against the
model. On a real table neither holds. Several parts lie around, some of them lookalikes, and
the target can be anywhere. Before metric tracking can start, the system has to answer two
questions the metric pipeline was never asked: **which part** is the target, and **roughly
where** it is.

These are the questions learned perception is good at (detection, instance segmentation,
open-vocabulary labels, appearance) and classical CAD-edge matching is weak at (it sees
geometry and edge polarity, not identity or finish). They are also exactly where a learned
model has the least business in the metric loop. The track 3 rule (ADR 0010) already says
"learned models propose, classical refinement measures"; this ADR extends it from a single
image and an operator click to a closed-loop G7 run with a scene to understand.

## Decision

### 1. The contract: Survey → Understand → Detect → Track → Follow

A cluttered G7 scene (`ObjectFollowSpec.scene: Option<SceneSpec>`; absent means today's
behaviour, serialized config and golden hashes) runs five stages:

1. **Survey.** The run starts at a high survey pose straight above the station (`survey_height_m`,
   default 0.55 m above the support plane; IK with the *assumed* hand-eye). The survey frame
   is the run's first wrist-camera capture, rendered exactly as every other frame.
2. **Understand.** One understand pass on that frame: proposals (if a source is configured)
   narrow the search, the classical detector searches, refines and verifies, and the result
   is a pose with an outcome `Found`, `Ambiguous` or `NotFound`
   (`vg_perception::scene_understanding`).
3. **Detect.** The found pose is refined by the model tracker on the survey frame and
   delivered as an ordinary `ObjectPoseObservation`, so the SE(3) filter initialises from it.
4. **Track** and 5. **Follow**: unchanged ADR 0016 machinery. The follower approaches from
   the survey pose to the goal, the tracker takes over, re-detection after loss stays local.

`Ambiguous` and `NotFound` deliver a `Lost` / `Ambiguous` observation: the robot **holds at
the survey pose** (and re-surveys up to `survey_attempts` times). It never moves on a guess.

The understand stage is **not free in simulated time**. Its result is pushed through the
existing observation channel with the stage's modelled latency added to the pipeline's
inference time (`understand_timing`: `PipelineLatencyModel.inference_mean_s` += latency, or
transport delay when no pipeline model is set), so it reaches the controller only after
proposer latency + search + refinement. The search cost is modelled, not measured, so runs
stay deterministic: `latency = proposer + per_khyp_s · hypotheses / 1000 + per_refine_s ·
refined`, calibrated against single-thread release wall time on the development machine
(`UnderstandCost`, 4.5 ms per 1000 chamfer hypotheses and 4 ms per refined hypothesis). The
measured wall time is logged next to it.

**Reach.** A straight-down wrist camera reaches about 0.60 m above the station on the UR5e
(0.65 m fails IK). At 0.55 m the survey frame covers about 338 × 254 mm of the support
plane; the 600 × 500 mm table would need about 1.08 m. The survey therefore covers the
target region and its surroundings, not the whole table. Covering the table needs more than
one survey pose (a raster of frames, out of scope here) or the external camera.

### 2. The proposal plug point

`vg_core::ObjectProposal` is one region proposal for one part instance: an axis-aligned
pixel box, an optional polygon, an optional part label, a confidence, and provenance
(`provider`, `model_version`, `license`, `wall_ms`). It is perception input with no pose.

`vg_perception::object_pose::detect_object_pose` is split into
`search_object_hypotheses` (oriented chamfer over the hint, optionally restricted to a
proposal region) and `refine_and_verify_object_pose` (RAPID refinement, dense
verification, ambiguity gap). `detect_object_pose` is their composition and is bit-identical
for existing callers (every golden hash unchanged). `detect_object_pose_in_proposal` and
`understand_with_proposals` use only the image, the model and `&AssumedCalibration`.

**What a proposal may do:**

- restrict the search: only grid hypotheses whose projected model centre falls inside the
  proposal's central region (`proposal_centre_fraction`, default 0.5 of the box) are scored;
- order the search: proposals are tried in confidence order;
- exclude by label: a proposal labelled as another part is skipped without a search.

**What a proposal may not do:**

- produce a pose, a depth or a covariance. The pose always comes from the classical
  refinement on image edges;
- override verification. A proposal whose best fit fails dense verification, or is
  ambiguous inside the proposal, is `RejectedVerification`; when no proposal verifies, the
  outcome is `Ambiguous` / `NotFound` and the robot holds;
- enter the control path. The controller sees an `ObjectPoseObservation` like any other.

Every proposal and what happened to it (`Chosen`, `RejectedLabel`, `RejectedVerification`,
`NotTried`) is logged on the survey step (`ObjectPoseStep.scene: SceneUnderstandingRecord`,
absent otherwise).

### 3. Proposal sources

`SceneSpec.proposals: ProposalSource`:

- **`none`** — the classical baseline. It is given the honest, efficient version of the job:
  the oriented chamfer search over the **whole survey footprint** (minus a margin, about
  ±149 × 107 mm at 0.55 m), the same 4 mm / 15° grid as ADR 0016, the top 12 refined
  (`search_refine_top`) instead of 5, and the same verifier. About 97,000 hypotheses, about
  0.48 s single-thread.
- **`simulated`** — a truth-derived proposer standing in for a model: one box per instance
  with at least a quarter of its mesh vertices in view, the box inflated
  (`box_inflation`), its centre jittered (`centre_noise_px`), missed (`miss_rate`) or
  given another instance's label (`confusion_rate`), with confidence jitter and a modelled
  latency (`latency_s`, default 0.15 s). Seeded, deterministic, computed on the simulation
  side. Provenance `provider = "truth_perturbed_sim"`, `model_version = license = "n/a"`:
  **no model name** (ADR 0008 rule 4). It shows what a proposer of a stated quality would
  buy; it is never a model result.
- **`frozen`** — replay of a `vg-scene-proposals/1` file (`SceneProposalFile`), keyed by the
  survey frame's fingerprint (below). A frame with no matching entry gets **no proposals**
  (and so is not found), never a fallback.

### 4. Truth isolation

The layout (target start, distractor assets, poses, scales, finishes) is drawn from its own
seeded stream (`LAYOUT_SALT`) in `vg-eval`; distractor truth reaches only the renderer
(`mesh_scene`), the simulated proposer and scoring. Perception receives the image, the
target's model, the assumed calibration and a search hint built from the assumed survey pose
and the nominal station; it is never told how many parts there are, what they are, or where.
The Studio receives the distractor instances for 3D display (`ObjectAssetWire.extra_instances`),
like every other truth pose it draws.

### 5. Frozen protocol extension (ADR 0010)

- `vg-cli g7-scene-export` writes the survey frames (`scenes/<id>.png`) and a truth-free
  `scenes.json` (`vg-survey-scenes/1`: id, split, image, width, height, block-mean
  fingerprint, target label, and the list of part labels in the set). No pose, layout,
  seed, render setting or distractor list: the forbidden-key rule of ADR 0010 holds and a
  test pins the record's key set. Dev / held-out split by scene index (even / odd).
- A proposal file (`vg-scene-proposals/1`) names `provider`, `model_version`, `license`
  and `fidelity` at the top and on every proposal, and one entry per scene with the frame's
  8 × 6 block means, a status and the measured inference `wall_ms`. On replay the
  fingerprint must match the rendered frame within 0.05 DN (ADR 0010); the proposals'
  provenance must match the file's. `wall_ms` becomes the modelled proposer latency unless
  the source overrides it.
- `--simulated-proposals` writes the simulated source's proposals for the set in the same
  format. The committed fixture `assets/proposals/g7_clutter_sim.json` (3 scenes) is such a
  file; a test replays it and requires it to equal the simulated source on the same frames.
- A real model writes this file from the sidecar (`ml/`). No Python side is added by this
  ADR; the sidecar change is a separate item.

### 6. Pre-registered evaluation gate

The question a learned proposer must answer is the U1 question on the same frames the
classical baseline sees. **Gate:** on N ≥ 200 held-out survey frames of the cluttered G7
scene set (tier C or better), learned proposals + classical refinement must beat the
classical survey-wide search on the **wrong-object + not-found rate** (paired exact sign
test on per-scene failure, one-sided p < 0.05), **without degrading pose error** of correct
finds (the upper end of the Student-t 95 % CI of the mean position error at most 0.1 mm
above the classical arm's mean) and without more **confidently wrong** outcomes (wrong
object or wrong pose) than the classical arm's one-sided 95 % upper bound. For the rate,
*not found* includes *ambiguous* (either way the robot holds without the part) and *wrong
object* includes *wrong pose*; a scene fails unless it is found correct (within 5 mm / 5°
of the target, the survey frame's accuracy at 0.55 m). The dev / held-out split of the
export is used as in ADR 0010: prompts and thresholds are chosen on dev only.

`vg-cli g7-scene-study` computes every number in this gate. The simulated sweep (miss,
confusion, box noise) states how good a proposer has to be before it pays.

## Consequences

- A learned model now has a closed-loop place in G7 that cannot move the robot by itself:
  it can only make the classical detector look in fewer places or skip a mislabelled part.
- The classical detector cannot tell a part from a **same-geometry variant with another
  finish**; that is an identity question, not a geometry question. With such a twin in
  view the classical arm is ambiguous or, when the twin's edges are stronger, confidently
  wrong (`status.md`). This is a property of CAD-edge matching, not of the search budget:
  more hypotheses do not help. An appearance check (a teach-image descriptor after the
  pose is known) would; that is `U4` (added, see the addendum).
- A simulated proposer whose labels are right is, by construction, an oracle for identity.
  Its rows say what a proposer with that miss / confusion rate would buy, nothing about
  whether any model reaches that rate on these images.
- With proposals configured, the stage searches **only** inside them: when every proposal
  is rejected or the target is missed, it does not fall back to the classical survey-wide
  search. Without a twin in view, a proposer that misses 10 % of instances is therefore worse
  than the classical search (178 vs 196 of 200, `status.md`). A fallback (proposals first,
  then the classical search, paying both latencies) is a possible extension; it is not part
  of this decision, so that a proposer's failures stay visible in the study.
- The survey covers about 34 × 25 cm, not the table. Wide-area search needs a raster of
  survey poses or a fixed overview camera.
- `UnderstandCost` is a modelled latency calibrated on one machine; it must be re-measured
  on any target (and on the device, `T8`).

## Addendum (2026-12-08): appearance identity check and the first real proposer

- **Appearance check (`F30`, `U4`).** `vg_perception::appearance` compares a part's
  appearance at a refined pose with a **teach image** of the target (one image of the part
  alone at the station, the operator's one-time input): the model is rasterised at the pose,
  each material region is eroded by 3 px, and the image is sampled through the distorted
  camera; per material the mean intensity, interquartile spread and mean gradient are
  compared as log ratios. `refine_and_verify_object_pose_filtered` drops refined poses that
  fail the check **before** the ranking and the ambiguity gap, so a twin the check rejects
  can no longer make the target ambiguous. It is an option of the understand stage
  (`SceneSpec.appearance`, absent = unchanged behaviour and hashes) and logs
  `SceneUnderstandingRecord.appearance` and `ProposalRecord.appearance_rejected`. It uses
  only the image, the model, the assumed calibration and the teach image.
- **Comparator of §6.** The gate's comparator for a learned proposer is the **strongest
  classical method with the same operator input**: classical search + full appearance
  check, both taught from the same image the proposer gets. The classical search alone is
  still reported.
- **Teach image in the export (§5).** `g7-scene-export` writes `references/<target>.png`
  and lists it in `scenes.json` (`references`); it carries no truth beyond what the
  operator's teach step would.
- **First real proposer.** `vg-ml-export-g7` (SAM 2.1 instances + DINOv3 / PE-Core
  one-shot identity, and an intensity control) was run under the frozen protocol and
  evaluated against a gate pre-registered in
  [`g7-scene-identity-study.md`](../../research/g7-scene-identity-study.md). Result and
  verdict: there and in `status.md`.
