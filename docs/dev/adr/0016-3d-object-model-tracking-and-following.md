# ADR 0016: 3D Object Model, Tracking and Following Contract (`G7`, `F26`)

- **Date:** 2026-12-08
- **Status:** Accepted
- **Related Items:** `G7` (roadmap), `F26` (backlog), `F27` (optional learned cold-start proposer), ADR 0002 (truth isolation), ADR 0008 (fidelity tiers), ADR 0009 (guidance-law interface), ADR 0015 (simulation loop core)

## Context

Every guidance task so far follows a planar part, a 2D contour or a 3D seam on a static or
planar-moving workpiece. G7 asks for a different capability: detect a real 3D workpiece,
track it while it moves in full 6-DoF, and keep the wrist camera at a fixed pose relative
to it. The real assets are the photo-derived `assets/workpieces/dome_fixture` (dark satin
plate, four holes, grey-green spherical cap; exact 4-fold symmetry) and `bead_snowflake`
(flat blue/white bead plate; near-6-fold symmetry broken by one short tip). Their GLBs are
display meshes (tens of thousands of triangles) built from estimated dimensions.

The thesis of the repository constrains the design: classical, model-based perception with
an honest covariance, a truth-free control path, deterministic CPU CI, and evidence tiers
that say what was simulated.

## Decision

1. **Simplified models are generated analytically, not decimated.**
   `scripts/build_workpiece_models.py` (standard-library Python, `--check` in CI) rebuilds
   each asset's `model.json` (`vg-object-model/1`, integer micrometres) from
   `geometry.json` / `landmarks.json`: a low-poly mesh with a material per face, tagged edge
   chains (`crease`, `rim`, `albedo`), analytic primitives (the dome's sphere cap), landmarks
   and the symmetry. The dome has 992 triangles and 6 edge chains, the snowflake 3,056
   triangles and 286 chains. Crease edges and albedo boundaries are therefore exact, which a
   decimated mesh would not give. GLBs stay display-only.

   Only edges that show in an image are tracking edges. Creases between faces of the same
   dark material (the dome's plate steps) have no contrast and are left out. So is the
   support-contact outline at `z = 0`, which the object's own cast shadow corrupts. Albedo
   edges carry their polarity (`bright_side`), and the tracker and the verifier accept only
   gradients of the expected sign.

2. **The model is task knowledge without a pose.** `vg_core::ObjectModel` (like `PartModel`)
   may reach perception and control. The motion (`vg_sim::ObjectMotion::Rigid6Dof`), the
   platform and the scenario's goal tolerances stay in `vg-sim` / `vg-eval`.

3. **Observation contract.** `vg_core::ObjectPoseObservation` carries `camera_se3_object`, a
   6×6 covariance of `[δp; δθ]` as a **left perturbation in the camera frame**
   (`p = p̂ + δp`, `R = Exp(δθ)·R̂`; `None` when it is unknown, and then no filter takes the
   pose), inlier ratio, residual, sample count, the resolved
   symmetry index and an `ObjectTrackState` (`Detecting`, `Tracked`, `Degraded`, `Lost`). It
   travels in the usual `ObservationEnvelope` with capture time and the assumed camera pose at
   capture.

4. **Perception is classical and truth-free** (`vg_perception::object_pose`):
   - a RAPID-style edge tracker:
     - samples visible creases, rims, albedo edges and the analytic cap silhouette;
     - removes hidden lines with the shared `vg_core::mesh_raster`, tested at full
       resolution on the sample's own pixel;
     - three coarse-to-fine passes of 1-D normal searches (20, 8, 4 px);
     - solves with IRLS Gauss–Newton on SE(3), Huber then Tukey weights;
     - covariance `κ·σ̂²·(JᵀWJ)⁻¹` (`κ = 4`, calibrated by Monte Carlo NEES, not by hand),
       plus an object-centred accuracy floor (0.25 mm, 0.1°) for the remaining shadow bias;
     - `Degraded` below a 0.6 inlier ratio, above a 0.5 px residual or with less than 0.75 of the
       model's visible edges in the image; `Lost` below 0.35 or with less than 0.5 of them, or
       when the matched edges leave a direction of the pose open (for example one straight edge).
       The covariance is then `None`.
   - an oriented-chamfer cold-start detector on the task-known support plane:
     - the top hypotheses are refined by the tracker;
     - a near-cyclic model (the snowflake) also has every near-symmetric copy of the best
       pose refined;
     - each refined pose is re-checked against dense (2 px) model-edge samples with
       polarity, and ranked by the samples without an image edge;
     - the result is `Ambiguous` unless the best *distinct* runner-up leaves at least 6 more
       samples unexplained, and unless the best fit itself tracks cleanly.

5. **Control fuses, predicts and feeds forward** (`vg_control::{se3_filter, object_follow}`):
   - a constant-velocity error-state Kalman filter on SE(3) updates at capture time, drops
     out-of-order frames, gates on NIS (χ²₆, 0.999) and unwraps symmetric measurements;
   - the follower commands PBVS on the camera pose error to `T̂·S_k*·object_se3_cam_goal`
     plus the camera twist that moves rigidly with the estimated object twist
     (feedforward). `k*` is fixed at lock-on;
   - it coasts on the prediction for at most `max_coast_s`, then holds, and latches
     `Stopped` after `max_dropout_s`. The FOV governor (`govern_pixels`) runs on the
     projected model points.

6. **Rendering.** `vg_sim::mesh_render` draws mesh workpieces and their carrier platform into
   the existing Tier B lit cell (same table, floor, light and noise model). Edge functions
   are evaluated on the cached undistorted per-pixel rays, so lens distortion stays exact.
   `Shading::Photometric` is not supported for meshes in v1.

7. **Closed loop.** `vg_eval::object_follow::ObjectFollowMode` runs on the loop core
   (ADR 0015). The wrist camera runs at 640×480, the cell's 320×240 camera scaled to the same
   field of view; at 320×240 the tracker error doubles and its covariance is no longer
   calibrated. Perception detects until lock-on, then tracks from the follower's filter
   prediction, and goes back to detection after 3 lost frames. The follow error is scored
   **at the workpiece**: where the true camera sees the object centre against where the
   true goal camera would see it, plus the relative rotation. The camera-side position error
   is also reported, but it scales an object rotation error by the 0.32 m stand-off. The FOV
   governor keeps the central 60 % of the model footprint in view.

8. **Evidence tier.** G7 results are **Tier B**. The same simplified CAD model draws the image
   and drives the tracker, so G7 numbers overstate real-world tracking accuracy. Tier C renders of the full-resolution GLBs are the
   follow-up that removes this caveat.

## Consequences

- One observation type and one filter serve any rigid, CAD-known workpiece. Adding an asset
  means one generator function.
- Feedforward is what lets the robot hold a fixed relation to a moving object. Without it a
  proportional law lags by `v/gain`. In a kinematic loop with perfect measurements, a 20 mm/s
  plus 6°/s object leaves a steady follow error of 10.4 mm without feedforward and 0.001 mm
  with it. In the full Tier B loop (`g7_dome_conveyor_wobble`: 15 mm/s conveyor, 6°/s
  turntable, 4° wobble, 3 mm heave; one seed) the follow error at the workpiece is
  0.21 mm / 0.23° RMS with feedforward and 7.6 mm / 3.8° without. Over 10 paired seeds with
  seeded placements (`vg-cli study g7-feedforward`) feedforward wins 10/10 (`p = 0.002`):
  0.235 mm against 7.59 mm mean.
- Measured accuracy (Tier B, release, one seed each; the scenario gates are re-measured):
  - tracking from a 3 mm / 3° prior: dome 0.21 mm / 0.01°, snowflake 0.26 mm / 0.003°;
  - mean pose NEES over 24 noise seeds: 4.0 (dome), 6.8 (snowflake);
  - cold start, N = 50 seeded placements per workpiece (`vg-cli g7-cold-start`): snowflake
    49 right and 1 ambiguous, dome 47 right and 3 ambiguous, none confidently wrong
    (one-sided 95 % bound ≤ 5.1 %);
  - follow RMS at the workpiece on the moving object (the four G7 presets): dome conveyor
    0.21 mm / 0.23°, snowflake turntable 0.58 mm / 0.49° with 0 symmetry flips, occlusion
    0.53 mm / 0.29° with re-acquisition on the first clear frame, fast motion (60 mm/s,
    30°/s) 0.40 mm / 0.21° with no FOV exit. Tables in `docs/dev/status.md`.
- The remaining tracker bias comes from the panel light's cast shadows (with shadows off the
  dome error drops from about 0.2 mm to 0.01 mm). It grows at oblique views: from 72°
  elevation and below, the near-side outline of the dark plate is a dark-on-dark crease, and
  its samples latch onto the plate's bottom edge against the bright platform. G7 goals look
  down at 80°. A contrast-aware sample selection helped at 60° but cost accuracy and one
  detection elsewhere, so it was not kept. This is recorded as an open question.
- Mono depth along the optical axis is the weakest direction. The covariance reports this,
  and `κ` is calibrated so the 6-DoF NEES stays near its dimension.
- The pose tracker is a CPU workload per frame: hidden-line raster, a few hundred 1-D
  searches and a 6×6 solve per iteration. It suits the i.MX95 budget, but it is not yet
  profiled there.
- An optional learned cold-start proposer (FoundationPose, `F27`) can later replace the
  chamfer search behind ADR 0010's frozen-file protocol, without changing the contract.

## Addendum (2026-12-08): workpiece identity and local models

The asset set is open. A workpiece is named by `vg_core::WorkpieceRef`: a built-in
`WorkpieceAssetId` (compiled in with `include_str!`) or a local slug (`[a-z0-9_-]+`, at most
64 characters, never a built-in name, so never a path). It serializes as the plain slug, the
same string `WorkpieceAssetId` wrote, so configurations, logs, reports and the regression
baseline did not change. A local model is a `vg-object-model/1` file at
`<dir>/<slug>/model.json` whose `object_id` equals the slug; it is loaded by a
`vg_core::WorkpieceLibrary` (built-ins plus at most one local directory, models cached as
`Arc<ObjectModel>`). The library is passed explicitly (`vg_eval::RunOptions::workpieces`,
default built-ins only; the server and CLI build it from `--workpiece-dir` or
`VG_LOCAL_WORKPIECES_DIR`). There is no global registry, and the wasm build has no local
directory. An unknown slug is a configuration error, and no error names a filesystem path.
Local models are kept out of git (`assets/privatepieces/` is ignored and checked in CI).

## Addendum (2026-12-08): mesh-derived models, occluding contours and render meshes

A model can now come from an arbitrary CAD mesh (STL or GLB) through
`scripts/import_workpiece_mesh.py`: headless Blender for GLB loading and decimation, the rest
plain Python (`scripts/mesh_import_core.py`, unit-tested without Blender). It welds, closes
T-junction cracks, flips sliver caps, removes faces that no direction sees, extracts crease
chains (dihedral above 40°, but not above 150°, which are export folds) on the
full-resolution mesh, seen from above the support and away from the contact outline,
estimates the cyclic symmetry about +Z, decimates a tracker mesh (< 5,000 triangles) and a
finer render mesh, and writes no file name, path or other provenance. Its output is
byte-for-byte deterministic.

The schema stays `vg-object-model/1` and grows by two optional fields. The built-in models do
not have them and parse as before:

- `occluding_contours: {smooth_max_deg, open_edges}` turns on occluding contours of the
  tracker mesh. `vg_core::ContourEdges` precomputes the edge adjacency once per model:
  every smooth edge (dihedral ≤ `smooth_max_deg`; sharper edges are already crease chains)
  with its two face normals and a smooth (wedge) normal, and open edges if `open_edges` is
  set (the importer clears it). For each pose, the edges whose faces turn opposite ways seen
  from the camera, and whose smooth normal is within 10° of grazing, are sampled like the
  crease chains, with no polarity (`bright_side: None`). The grazing test rejects folds
  between decimation facets that face the camera. They pass through the same hidden-line
  test, normal search and IRLS as the crease chains. The detector adds the contours of each
  yaw hypothesis to its fixed samples.
- `render_mesh: {positions_um, normals_e4, triangles, face_material}` is a finer mesh with
  per-vertex normals (split at creases) that the tier B renderer draws instead of the
  tracker mesh, with interpolated normals, and that also casts the shadows. The tracker never
  reads it.

The public stand-in `turned_housing` (built-in) is generated by
`scripts/make_turned_housing_stl.py` as a deliberately messy STL and imported by the same
importer. `scripts/build_workpiece_models.py --check` re-runs only the Blender-free steps
(chains, symmetry, material and contour settings) and checks that the meshes are well formed.

What the render-mesh/tracker-mesh split shows: the image no longer comes from the exact
facets the tracker matches, so the tracker's own decimation error (its contours run along a
4,000-triangle approximation of a 24,000-triangle surface) is part of the measured error.
It is still the same CAD geometry, in a renderer with the same camera model. Manufacturing
deviation, real materials and real optics stay out, so tier B still overstates real
accuracy.

## Addendum (2026-12-08): model tolerance and weakly pinned yaw

A tracker model decimated from a real CAD mesh is not exact. On a detailed local workpiece,
the residual at the true pose stayed above the fixed `Degraded` threshold (0.5 px). Every
track was `Degraded` and every detection ambiguous, although the best hypothesis was right.
Three causes were found. The importer fixes the modelling error and measures the
decimation error:

- **Crowded chains.** A narrow chamfer or fillet gives two crease chains a fraction of a
  millimetre apart. They image as one blurred edge, and the normal search of each latches onto
  whichever is stronger. The importer now drops a chain that runs within `--min-separation`
  (default 1 mm, about 2 px at the G7 stand-off) of a longer kept one for half its length.
- **Decimation.** On a detailed part, the tracker mesh (< 5,000 triangles) departs measurably
  from the source surface. Its contours and its hidden-line test carry that error.
- **Smooth silhouettes** against a dark background are shaded down to the background level
  near grazing, so the strongest gradient lies a little inside the true outline. This is
  physics, not a modelling error, and stays.

The importer writes the decimation error as an optional, measured field,
`model_tolerance_um`: the RMS two-sided surface distance between the stored tracker mesh and
the cleaned full-resolution mesh, combined in quadrature with the RMS of the chain
simplification (`chain_tol / √3`). The surface distance uses area-weighted samples on each
mesh, with distances capped at 1 mm: a detail the decimation removed is an outlier for the
tracker, not a bias. The field is geometric, so it does not depend on the camera. The tracker
projects it at the object's range (`f · tol / z`) and adds it in quadrature to the `Degraded`
residual threshold and to the detector's dense verification tolerance. It also widens the
covariance floor: position by `tol`, orientation by `tol / r`, where r is the model's radius.
The empirical residual variance already grows with the residual. The ambiguity rule (a best
fit that does not track cleanly is not confident) follows from the state.

A second optional field, `yaw_edge_fraction`, is the share of crease-chain length that lands
farther than 0.5 mm from every chain when the part turns by ±5° about +Z. A body of
revolution scores 0. Below 0.35 the detector treats the yaw as weakly pinned, which changes
two things:

- It turns its best pose through the whole circle in 2° steps, compares the model's edges with
  the image's, and refines the 8 best yaws.
- It counts poses more than 2° apart as distinct, instead of 10°.

A competing yaw then either loses on unexplained edges or makes the result ambiguous; it is
never hidden. This was the failure mode of `turned_housing`: 13 of 50 cold
starts were confidently wrong, all by 2–11° in yaw.

The analytic built-ins have neither field and run bit-identically.
`build_workpiece_models.py --check` recomputes both fields from the committed tracker mesh
and chains, without Blender.

## Addendum (2026-12-09): robot occluders in the mesh renderer

Decision 6 gains an optional input: `MeshScene.robot` draws the UR5e link capsules and a held box into the same frame (occlusion, Lit shading, cast shadows; ADR 0012 addendum). It is empty for every G7 preset, so G7 images and results are unchanged. It is meant for a static camera that watches the robot; it has not been tried with the wrist camera.

## Erratum (2026-12-09): normal-search radii

Decision 4 lists the three normal-search radii as 20, 8 and 4 px. The tracker has always
used `search_radius_px · 0.5^pass`, floored at `refine_radius_px` (default 4 px): **20, 10
and 5 px**. The code is unchanged; the text above is kept as written and corrected here.
ADR 0018 scales these radii with the image scale on a static camera
(`ObjectTrackerConfig::for_image_scale`); G7 does not.

## Amendment (2026-12-23): which pose a cold start accepts

**More starts.** The tracker finds the right pose from any start near it, but the search gives only
five. Three kinds of start are added at the best pose: the copies of a near-cyclic model, the 8
best yaws of a weak-yaw model, and places near the support plane. For the last kind the model's edges
are laid over the image's at 13 heights (±6 mm around the plane, 1 mm steps), at each height where
they lie closest (±3 mm sideways, 1 mm steps). Each height that fits better than its neighbours gives
a start. Without these starts the dome could settle one plate thickness (4 mm) too high. The height
range is there for a wrong plane height: with the start exactly on a plane that is 5 mm too high, 16
of 400 domes were accepted 4 mm too high. One start at the best height alone is not enough: beside a
soft shadow the best height can be the wrong one, and 4 of about 3,820 domes at the image edge were
then accepted 3.1 to 3.9 mm off. With a start at each height that fits, none was, with the lamp of the
built-in cell. With other lamps wrong poses remain (#257), and a plane assumed 8 mm or more too high
gives some with the built-in lamp too. On the same scenes and 600 with the housing, 4 right starts are
now refused, all at the limit of 0.75 in the image, and 17 are gained. Two conditions set before that
series are missed by it; the change was made on 2026-12-24 all the same, because a refusal is the
cheaper error ([results](../results/object-following.md#cold-start-a-shadow-beside-the-dome)).

The search also gives its best 5 places that are far enough from the first one for a part of its
own. Without them all starts can lie on a neighbour of the same shape: 3 of 300 snowflakes with a
second one 0 to 10 mm beside them were taken for the wrong one.

A start only adds a candidate. The pose with the fewest unsupported edge samples still wins. Samples
that cannot be checked, because the robot hides them or they lie outside the image, count with the
highest miss rate that the checked ones allow (95 %). A pose therefore does not win by lying mostly
outside the image.

**Which edges decide.** The candidates share most of their edges, and shared edges say nothing about
the choice. For the best pose against each other one, the detector uses only the edges that one of
the two has and the other does not (none within twice the verification tolerance, 3 px). It
compares two cases: the pose is right and each of these edges has support in the image with
probability 0.7, or it is wrong and has support by chance with 0.25. Neighbouring samples gain and
lose support together, so four count as one. The best pose is accepted if the odds for it are at
least 100 to 1 against every other pose. Few telling edges cannot reach these odds,
so the result is then ambiguous. One set of numbers serves all parts. Poses that are equal under the
declared symmetry are no rivals. A part that looks symmetric but does not declare it is refused.

**Two equal parts.** Two parts of one shape can both be in the image, and then the odds mean
nothing. Their origins cannot be closer than the smallest of the bounding radius and the two widths
of the part (dome 85 mm, housing 80 mm, snowflake 46 mm). If a pose at least that far away has 65 %
of its own edges in the image, a second part is there and the result is ambiguous. The limit was set on 600 cluttered scenes with domes, 300 of them with a second dome of the same shape:

| At the place | Highest share of its edges found |
|---|---|
| Second part, entirely in the image (225 scenes) | 70 % and more |
| Second part, partly outside the image (68 scenes) | 37 to 85 % |
| No part | 59 % at most |
| A dome of 0.85 times the size, matched at a wrong depth | up to 74 % |

A second part that is half outside the image can thus stay unnoticed; the accepted pose was then
always the part that is entirely visible. A smaller part of the same shape can count as a second one
or rank first (3 of 300 scenes without a twin), and an empty place above 65 % would count too. In
these scenes the start was refused and no wrong pose accepted. The share is in the log (`other_place_support`). Which of two equal parts is meant stays
the job of the task.

**Why a start is refused.** The log and the Studio name one of three reasons: the best pose does
not fit clearly (`fit_unclear`, its state is `Degraded` or `Lost`), another pose fits as well
(`poses_tie`), or there is a second part (`second_part`). They add that too little is in the image
(`needs_more_in_view`) in two cases: `fit_unclear` with less than 0.75 of the part in the image, and
`poses_tie` if the edges outside the image could decide. In the first case less than 0.75 must also
hold for the pose that finds the most of its edges, because a wrong pose can lie mostly outside and
still fit the little it has in the image. This does not catch every such case: in 2,704 development
scenes 7 had the advice although the first pose was more than 5 mm off and 0.75 or more of the part
was in the image, and 4 of them keep it. Three right ones are lost: there the
pose was right and only its share in the image, 0.73 to 0.75, was too small. The move must not rely on
the advice as it is. The second case holds if the odds from the edges in the image, and the most that those outside could add if all of them were found, reach the limit. An end
that is covered in the image is not blamed on the image border. While following, `Degraded` only lowers
the trust in a frame; at the cold start it refuses the pose, because nothing else confirms it.

**What the odds are not.** They are no probability in clutter: other parts' edges give support more
often than 0.25, and a place without a part reached 10^20 for itself. The limit is set by the view in
which it decides, the snowflake partly outside the image. In 900 such scenes the 65 wrong poses that
tracked cleanly had odds of at most 10^0.3; 269 of the 322 right ones had more than that, 221 more
than 100 to 1. In the other scenes the additional starts leave no wrong pose for this test to find.

Measured on the telling edges of renders (tier B):

| Part | Support, right pose | Support, its rivals | Scatter against independent samples |
|---|---:|---:|---:|
| `turned_housing` | 0.73 | 0.02 | 3.5 times |
| `bead_snowflake` | 0.90 | 0.00 | 1.6 times |
| `dome_fixture` | 0.72 | 0.12 | 5.7 times |

**How much must be in the image.** The inlier ratio counts only samples inside the image; an edge
outside it is not missing. Edges that are left can all fit while the pose is wrong, so the share of
the model's visible edges in the image has limits of its own. Of 700 dome renders
with placements up to 110 mm off the station, these passed the ratio (0.6) and the residual (0.5 px):

| Share in the image | Poses | More than 1.5 mm or 1° off | Largest error |
|---|---:|---:|---:|
| 0.4 to 0.5 | 116 | 70 | 27 mm |
| 0.5 to 0.6 | 72 | 28 | 3.3 mm |
| 0.6 to 0.7 | 59 | 16 | 4.6 mm |
| 0.75 and more | 108 | 0 | 0.9 mm |

The last row does not hold in general: with only one start near the support plane, 4 of about 3,820
later dome starts with 0.75 and more in the image were 3.1 to 3.9 mm off.

The dome sets the limits: `Degraded` below 0.75, `Lost` below 0.5, where the run already calls the
part out of view. The other two parts need less: with 0.55 in the image none of their 493 poses was
off. One limit for all parts costs them right starts between 0.6 and 0.75 in the image: of 88
housings the old code started 47 right and the new one 1, of 396 snowflakes 167 and 0.

**Open.** 16 % of the dome's samples lie on the circle where the dome meets its plate. The image
shows no edge there, so a right pose of the dome has an inlier ratio of about 0.77.

## Amendment (2026-12-23): one look from another place after a refused start

Decided, not implemented yet. The setting will be `ObjectFollowSpec::look_again`, off by default. It
stays off by default until collisions are checked, also after its final test has passed.

**Why.** The snowflake has six equal arms, and one of them has a shorter end. Of 305 scenes with 0.75
to 0.9 of it in the image, that end was outside in 114, and all 114 starts were refused: the first
pose was right in 61 and turned by 60° or 120° in 53. No rule can decide them from that image. The
robot then looks again from the same place and stops after 1 s.

**Evidence is a number of edge points.** One visible end gives about 24 of them, at best odds of
10^2.47 against the limit of 10^2; three points that disagree are enough for a refusal. Starts with
the part at the edge of the image pass the limit closely (median 10^2.37), so a real image with more
noise would be refused more often. **Bring the whole part into view, with or without this move.**

**Which pose is judged (`H113`).** The pose with the fewest unsupported edges is not always the one
that the differing edges prefer. The detector judges the pose that no other refined pose at the same
place beats by the limit; of several such poses the one with the fewest unsupported edges. If each
is beaten by another one, the start is refused. Poses far enough apart for two parts are not compared
here, because between two places the odds mean nothing. In two of 2,000 ordinary scenes the right pose had 21 to 23 of its 23 differing edges in the
image, the first-ranked one none of 23 and 25, and the start was refused.

**When the robot may move.** All of these must hold in three refused images in a row:

- The part stands still. The run refuses `look_again` together with a moving part and names the scenario.
- The reason is `poses_tie`; or it is `fit_unclear` only because 0.5 to 0.75 of the part is in the
  image, while inliers and residual pass their limits for `Tracked`. Never after `second_part`.
- All remaining poses have their centre within 5 mm of the first one, and the three images agree
  within 5 mm too. Remaining is every refined pose that the first one does not beat 100 to 1. That is
  the full list of the verdict, not the four poses in the log.
- There is one part at a known station. The survey of a cluttered scene (ADR 0017) does not move:
  how good the centre is there has not been measured.

Measured on development scenes, distance of the first pose's centre from the true one where the
remaining poses agree:

| Reason | Scenes | More than 5 mm off (95 % interval) | Largest |
|---|---:|---:|---:|
| `poses_tie` (snowflake only) | 506 | 0 (at most 0.75 %) | 1.2 mm |
| Fits, 0.5 to 0.75 in the image (three parts) | 896 | 0 (at most 0.43 %) | 4.6 mm |
| Other `fit_unclear` | | excluded, some were 50 mm off | 50 mm |

**Where to.** Only the centre is used, no turn and no height of the unconfirmed pose. The camera
keeps its height and tilt and moves sideways the shortest way until a circle about the centre is in
the image: the radius of the part plus 5 mm for the error of the centre, 10 px from the image edge.
Before that, the model says whether the view can decide at all: for each turn that counts as another
pose, the differing edges in this view must give the limit with the support that the rule assumes
(0.7 and 0.25). For the snowflake one end gives 10^1.1 and both ends 10^2.3 with that support; the
10^2.47 above is one end in a perfect image. This needs only the
edges of the model, so it holds for local parts. This is stricter than the text of a refusal, which
asks only whether the edges outside the image could decide: a text costs nothing, a move does.
If the circle does not fit into the image, or the
view cannot decide, the robot stays and the reason says so.

**The move.** At most one per run, at most 90 mm, at 50 mm/s: a fifth of the 0.25 m/s that every
command may have, and 1.8 s for the longest way. Before it starts, the whole way is checked for joint
limits and reach. It ends after 5 s at the latest, and a stop ends it in the same step. No image prolongs
it, and images taken on the way are not used and cannot start a second one. The next image is taken at rest, after which the start has the usual 1 s. If it is
refused again, the robot holds and stops as today.

**What is not checked.** No command of the simulator is checked for collisions, neither with
obstacles nor of the arm with itself, and this move is no exception. Whoever switches it on must know
that the space beside the part is free.

**What the log says.** The move is a phase of its own with its reason. A refusal says "the edges that
could tell the poses apart are outside the image" if that is so, also when the move is off.

**Final tests, fixed before they run.** The detector and the move are tested apart, each on scenes
that nothing was developed on.

| First seed | Scenes | For | Limit for lost starts |
|---|---|---|---:|
| 2,720,000 | ordinary, 2,000 per part | detector | 0.5 % |
| 2,730,000 | with a second part 0 to 10 mm away, 500 per part | detector | 2 % |
| 2,750,000 | dome, 0.75 to 0.9 in the image, 3,200 | detector | 0.5 % |
| 2,770,000 | housing and snowflake, 0.75 to 0.9 in the image, 1,000 each | detector | 1 % and 4 % |
| 2,710,000 | 0.4 to 0.9 in the image, 1,000 per part | move | 5 % |
| 2,740,000 | closed loop with the move, 400 per part; again with the support plane 5 mm off | move | |

*Detector.* No wrong pose (more than 3 mm or 5° off) in any row. A lost start was right with the
program before and is refused now; the upper end of its 95 % interval is at most the limit. Gained
starts and small errors (more than 1.5 mm or 1°) are counted, without a limit. If a wrong pose is
accepted, `H89` stays open. Nothing is tuned on these scenes.

The detector rows have not run. They wait for the change that also handles other lamps, and half of
the scenes in each row will then have a random lamp. The program before is `a6950edb`. The limits
follow development scenes with the lamp of the built-in cell. There these starts were lost, with 0.75
and more in the image: 3 of 3,818 domes, 1 of 758 housings, 4 of 431 snowflakes; and 0 of 2,996
ordinary ones. The counts join two sets: from 2,110,000 a single start near the support plane against
the new ones, and from 2,116,000 (housing and snowflake) the program before against the new one. At
these rates each limit is met with a chance of 0.95 or more. With a second part (from 2,120,000) none
of 888 right starts was lost.

*What the dome row can show.* These numbers hold if all starts have the lamp of the built-in cell; they
are to be calculated again before the final test, in which half of the scenes have other lamps. With the lamp of the built-in cell the program before accepted a wrong
pose in about 0.1 % of such starts. About 3,150 accepted starts would show about three of them, and
none at all with a chance of 4 %. No wrong pose there means a rate of at most 0.12 % (95 % interval).

*Move.* No wrong pose; the limit for lost starts holds per part with 0.6 and more in the image, after
at most one move; no command of the move above its limits; ordinary scenes as before.
