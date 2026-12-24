# Scenes and switches of the review of #328 (22e58a79)

Written from the record of the review; nothing was run again. My result files and programs are deleted.

## Corrections to the report

- **10 lamps, not 11.** There were 12 series; two lamps had two series each. The totals stay: 4,200 scenes, 4,128 accepted, 4 wrong.
- **Starts at every third height do not repair 2932427 fully.** The pose is then 1.75 mm and 0.89° off: a small error, not a right pose. With every height it is 2.49 mm and 1.08° off, also a small error.

## Common to all scenes

- Study `g7-cold-start`, placement ±25 mm (default). A scene depends on its seed only. The series ran in pieces of 25 with `--trials 25`; one scene is `--trials 1 --base-seed <seed>`.
- Parts: dome = `g7_dome_conveyor_wobble`, housing = `g7_housing_turntable`, snowflake = `g7_snowflake_turntable_tilt`.
- Lamp: centre in the frame of the table (m), size (m). The panel always faces down and has 4 × 4 samples. **Built-in lamp: centre (0, 0.18, 1.3), size 0.8 × 0.6.**
- `RV_DZ` is added to the assumed height of the support plane, in mm. **Plus means: assumed too high.** The part stays where it is.
- Without the `RV_` variables my build gave the same reports as `vg-cli-final` on 25 domes and 25 snowflakes from 2903000, `--in-view 0.75,0.9`. That was my first build. The second one added `zero`, `third`, `RV_GRID` and the lines `RVH` and `RVT`; I did not repeat the comparison for it.
- `<rv>` is `vg-cli` with the patch below.

## The scenes

"Share" is the true share of the visible edges in the image (`in_view` in the report). No second part unless stated.

| Seed | Part | Lamp centre; size | Plane | Share | Result |
|---|---|---|---:|---:|---|
| 2911039 | dome | (0.7, 0.18, 1.3); 0.8 × 0.6 | 0 | 0.780 | accepted, 3.65 mm, 0.95° |
| 2911103 | dome | (0.5, 0.5, 1.0); 0.1 × 0.1 | 0 | 0.774 | accepted, 3.56 mm, 0.87° |
| 2932384 | dome | (−0.7, 0.18, 1.3); 0.8 × 0.6 | 0 | 0.767 | accepted, 3.32 mm, 0.54° |
| 2932427 | dome | (−0.7, 0.18, 1.3); 0.8 × 0.6 | 0 | 0.819 | accepted, 3.33 mm, 0.83° |
| 2932030 | dome | (−0.7, 0.18, 1.3); 0.8 × 0.6 | 0 | 0.888 | 22e58a79 right (0.28 mm); `each` accepts 3.25 mm, 0.57°; `third` accepts 3.68 mm, 0.67° |
| 2901110 | snowflake, **second part** | **built-in** | 0 | 0.86 | `fit_unclear` with the hint; first pose 49.9 mm, 60.1° off |
| 2916059 | snowflake | (−0.45, 0.45, 0.6); 0.4 × 0.4 | 0 | 0.89 | `fit_unclear` with the hint; first pose 49.9 mm, 119.96° off, 0.441 of it in the image |
| 2917097 | snowflake | **built-in** | **+5 mm** | 0.84 | `fit_unclear` with the hint; first pose 50.69 mm, 120.2° off |
| 2955122 | snowflake | built-in | 0 | not in my record | 22e58a79 right; `zero` refuses it, reason probably `poses_tie` (from the counts of the series) |

Commands. All have `--in-view 0.75,0.9`:

```sh
D=g7_dome_conveyor_wobble; F=g7_snowflake_turntable_tilt; V="--trials 1 --in-view 0.75,0.9 --out x.json"
RV_LX=0.7 <rv> g7-cold-start $D --base-seed 2911039 $V
RV_LX=0.5 RV_LY=0.5 RV_LZ=1.0 RV_SX=0.1 RV_SY=0.1 <rv> g7-cold-start $D --base-seed 2911103 $V
RV_LX=-0.7 <rv> g7-cold-start $D --base-seed 2932384 $V
RV_LX=-0.7 <rv> g7-cold-start $D --base-seed 2932427 $V
RV_LX=-0.7 RV_STARTS=each <rv> g7-cold-start $D --base-seed 2932030 $V      # and RV_STARTS=third
vg-cli-final g7-cold-start $F --base-seed 2901110 --second-part 1.0 $V       # no patch needed
RV_LX=-0.45 RV_LY=0.45 RV_LZ=0.6 RV_SX=0.4 RV_SY=0.4 <rv> g7-cold-start $F --base-seed 2916059 $V
RV_DZ=5 <rv> g7-cold-start $F --base-seed 2917097 $V
RV_STARTS=zero <rv> g7-cold-start $F --base-seed 2955122 $V
```

The five domes also ran as single scenes with the same result. The four snowflakes ran only inside their pieces of 25, so `--trials 1` is untested for them.

**Why the author does not see the three hints.** Two of the three have the built-in lamp, but each needs one more option:

- 2901110 needs `--second-part 1.0`. The study places that part: same shape and finish, random direction and yaw, gap 0 to 10 mm, all from the seed. It ran with `vg-cli-final`, without my patch, in the series of 200 from 2901000.
- 2917097 needs the assumed plane 5 mm too high (`RV_DZ=5`).
- 2916059 had the low lamp. It is no case for the built-in one.

With the plain options these are other scenes. 2116029 and 2116438 are in the author's own series (`dv/`, built-in lamp, no second part): the hint is set, true share 0.818, first pose 49.9 and 50.1 mm off.

## Plane too high: wrong domes

Built-in lamp, no second part, 150 scenes from 2910000 per height:

```sh
RV_DZ=8 RV_DUMP=1 <rv> g7-cold-start g7_dome_conveyor_wobble --trials 150 --base-seed 2910000 --in-view 0.75,0.9 --out x.json
```

- **+8 mm, 22e58a79, all 3 wrong:** 2910036 (3.75 mm, 0.42°), 2910038 (4.17 mm, 0.60°), 2910109 (3.66 mm, 0.68°).
- **+8 mm, other starts:** `none` has the same 3 (3.79, 4.17 and 3.66 mm). `zero` has 5: these 3 and 2910075 (3.55 mm), 2910140 (3.71 mm). `each` and `third` have none.
- **+9 mm, 14 wrong, 8 in my record:** 2910011 (3.18 mm), 2910036 (3.72), 2910038 (3.91), 2910041 (4.38), 2910045 (4.29), 2910068 (3.97), 2910074 (4.10), 2910075 (3.40). **The other 6 seeds are not in my record**; the command above with `RV_DZ=9` lists them. In 23 of the 150 scenes the right pose was no candidate.
- **−9, −7, −5, +5, +7 mm:** no wrong pose in 150 scenes each. Refused: 5, 4, 2, 0, 0.

## The lamps: 12 series, 10 lamps

Domes, `--in-view 0.75,0.9`, plane 0, no second part, starts of 22e58a79. "Right" is up to 1.5 mm and 1°, "small" up to 3 mm and 5°.

| Series | Lamp centre; size | Scenes from | Number | Right | Small | Refused | Wrong |
|---|---|---:|---:|---:|---:|---:|---|
| lxp | (0.7, 0.18, 1.3); 0.8 × 0.6 | 2911000 | 200 | 192 | 1 | 6 | 1: 2911039 |
| lxq | same lamp | 2930000 | 1000 | 985 | 2 | 13 | 0 |
| lxn | (−0.7, 0.18, 1.3); 0.8 × 0.6 | 2932000 | 600 | 575 | 8 | 15 | 2: 2932384, 2932427 |
| lym | (0, −0.6, 1.3); 0.8 × 0.6 | 2911000 | 200 | 198 | 0 | 2 | 0 |
| lyp | (0, 0.9, 1.3); 0.8 × 0.6 | 2911000 | 200 | 197 | 0 | 3 | 0 |
| lbig | (0, 0, 0.9); 1.2 × 1.2 | 2911000 | 200 | 197 | 0 | 3 | 0 |
| lsmall | (0.5, 0.5, 1.0); 0.1 × 0.1 | 2911000 | 200 | 195 | 2 | 2 | 1: 2911103 |
| lsq | same lamp | 2934000 | 600 | 582 | 4 | 14 | 0 |
| hs_p | (0.55, 0, 0.6); 0.5 × 0.5 | 2915000 | 250 | 246 | 1 | 3 | 0 |
| hs_n | (−0.45, 0.45, 0.6); 0.4 × 0.4 | 2915000 | 250 | 242 | 4 | 4 | 0 |
| hs_nn | (−0.45, −0.45, 0.6); 0.4 × 0.4 | 2915000 | 250 | 246 | 0 | 4 | 0 |
| hs_low | (0, 0.8, 0.5); 0.3 × 0.3 | 2915000 | 250 | 246 | 1 | 3 | 0 |

Lamps, scenes and sizes were my choice, and 2911000 and 2915000 are the same placements under several lamps. The total is no rate for a real cell.

Other runs with the lamp of hs_n, none wrong: 200 snowflakes (58 right, 142 refused) and 200 housings (196 right, 4 refused) from 2916000, 300 ordinary domes without `--in-view` from 2918000 (299 right, 1 refused).

**Start variants on the same scenes:** wrong poses, then refused.

| Series | `none` | 22e58a79 | `zero` | `third` | `each` |
|---|---|---|---|---|---|
| lxp, 200 | 3, 5 | 1, 6 | 0, 6 | 0, 6 | 0, 6 |
| lxn, 600 | 11, 23 | 2, 15 | 1, 13 | 1, 11 | 1, 12 |
| lsmall, 200 | 1, 3 | 1, 2 | 0, 2 | 0, 2 | 0, 2 |
| plane +8 mm, 150 | 3, 8 | 3, 7 | 5, 6 | 0, 4 | 0, 3 |

- Wrong with `none`, lxp: 2911039, 2911103, 2911151.
- Wrong with `none`, lxn: 2932070, 2932087, 2932250, 2932273, 2932295, 2932336, 2932384, 2932426, 2932427, 2932538, 2932580.
- Wrong in lxn with `zero`: 2932427. With `third` and with `each`: 2932030.

## Switches

| Variable | Effect |
|---|---|
| `RV_LX`, `RV_LY`, `RV_LZ` | centre of the lamp (m); a missing one keeps the value of the cell |
| `RV_SX`, `RV_SY` | size of the lamp (m) |
| `RV_DZ` | added to the assumed plane height (mm) |
| `RV_TILT` | part turned about its own X axis (degrees) |
| `RV_STARTS` | `none`: only the lowest cost; `zero`: minima and the assumed height; `third`: minima and −6, −3, 0, 3, 6 mm; `each`: all 13; otherwise as 22e58a79 |
| `RV_ORACLE` | adds a start at the true pose (diagnosis only) |
| `RV_NOH113` | turns the rule of H113 off |
| `RV_GRID` | steps sideways along the axes of the part; replaced by 0e2cc64 |
| `RV_DUMP` | prints per scene the seed (`RVS`), a point near the short end of the snowflake and whether it is in the image (`RVT`), the cost by height (`RVH`), every refined pose with its error (`RVC`, 0 is the judged one) and the H113 result (`RVJ`) |

They apply to `g7-cold-start`; the lamp applies to every render of a cell. The true pose passes through a global variable in `vg-perception` for the dump, so **this patch is for diagnosis and must not be merged**. With `RV_DUMP`, a run needs one thread for the scenes, as this study has.

## Patch against 22e58a79

Rebuilt from my edits, both builds in one, in the final state. `git apply --check` passes on 22e58a79. I have not compiled this rebuilt file; the same edits compiled in the review. The order of two lines that print can differ.

On 0e2cc64 all parts apply except two in `verify.rs`: `RV_GRID`, which that commit replaces, and `RV_ORACLE`. Neither is needed for the scenes above; `git apply --reject` leaves only those two out.

```diff
diff --git a/crates/vg-perception/src/lib.rs b/crates/vg-perception/src/lib.rs
index dffc4cc..c3e31ad 100644
--- a/crates/vg-perception/src/lib.rs
+++ b/crates/vg-perception/src/lib.rs
@@ -33,7 +33,7 @@ pub use laser3d::{
     CrossSensorWatchdogReading, LaserSeamTracker, LaserSeamTrackerConfig, LaserTrackOutcome,
     OverheadSeamPrior, check_overhead_stripe_consistency, localize_surface_from_overhead,
 };
-pub use object_pose::{
+pub use object_pose::{RV_TRUTH, 
     DETECT_CANDIDATES, DetectHypothesis, ObjectDetectOutcome, ObjectPoseOverlay,
     ObjectSearchResult, ObjectTrackOutcome, ObjectTrackerConfig, OcclusionMask,
     REFERENCE_PX_PER_MM, SupportPlaneHint, covariance_about_object_origin, detect_object_pose,
diff --git a/crates/vg-perception/src/object_pose/mod.rs b/crates/vg-perception/src/object_pose/mod.rs
index bbd96e8..4d09f2b 100644
--- a/crates/vg-perception/src/object_pose/mod.rs
+++ b/crates/vg-perception/src/object_pose/mod.rs
@@ -47,7 +47,7 @@ pub use detect::{
 pub use occluders::occluder_outlines_px;
 pub use search::{ObjectSearchResult, search_object_hypotheses, search_object_hypotheses_in};
 pub use tracker::{track_object_pose, track_object_pose_in, track_object_pose_masked_in};
-pub use verify::{
+pub use verify::{RV_TRUTH, 
     refine_and_verify_object_pose, refine_and_verify_object_pose_filtered,
     refine_and_verify_object_pose_filtered_in, refine_and_verify_object_pose_in,
 };
diff --git a/crates/vg-perception/src/object_pose/verify.rs b/crates/vg-perception/src/object_pose/verify.rs
index 48b4d9b..94d83d3 100644
--- a/crates/vg-perception/src/object_pose/verify.rs
+++ b/crates/vg-perception/src/object_pose/verify.rs
@@ -33,6 +33,9 @@ struct EdgeSupport {
     supported: bool,
 }
 
+/// Review only: truth and symmetry of the scene, for the dump.
+pub static RV_TRUTH: std::sync::Mutex<Option<(Isometry3<f64>, Vec<Isometry3<f64>>)>> = std::sync::Mutex::new(None);
+
 /// Dense check of a solved pose.
 struct CheckedEdges {
     /// The visible samples in the image.
@@ -256,6 +259,7 @@ impl<'a> EdgeOverlay<'a> {
                     steps(PLANE_START_HALF_M, PLANE_START_STEP_M).map(move |dy| [dx, dy])
                 })
                 .map(|[dx, dy]| {
+                    let [dx, dy] = if std::env::var_os("RV_GRID").is_some() { let v = upright * Vector3::new(dx, dy, 0.0); [v.x, v.y] } else { [dx, dy] };
                     let place =
                         Translation3::new(at.translation.x + dx, at.translation.y + dy, z_m + dz);
                     let pose = camera_se3_world * Isometry3::from_parts(place, upright);
@@ -268,6 +272,14 @@ impl<'a> EdgeOverlay<'a> {
                 .filter_map(best_at)
                 .collect();
         let cost = |k: usize| by_height.get(k).map_or(f64::INFINITY, |h| h.0);
+        if std::env::var_os("RV_DUMP").is_some() { println!("RVH {:?}", by_height.iter().map(|h| (h.0 * 1000.0).round() / 1000.0).collect::<Vec<_>>()); }
+        match std::env::var("RV_STARTS").as_deref() {
+            Ok("none") => return by_height.iter().min_by(|a, b| a.0.total_cmp(&b.0)).map(|h| h.1).into_iter().collect(),
+            Ok("each") => return by_height.iter().map(|h| h.1).collect(),
+            Ok("zero") => { let m = by_height.len() / 2; return (0..by_height.len()).filter(|&k| k == m || (cost(k) <= cost(k.wrapping_sub(1)) && cost(k) <= cost(k + 1))).map(|k| by_height[k].1).collect(); }
+            Ok("third") => return (0..by_height.len()).filter(|&k| k % 3 == 0 || (cost(k) <= cost(k.wrapping_sub(1)) && cost(k) <= cost(k + 1))).map(|k| by_height[k].1).collect(),
+            _ => {}
+        }
         (0..by_height.len())
             .filter(|&k| cost(k) <= cost(k.wrapping_sub(1)) && cost(k) <= cost(k + 1))
             .map(|k| by_height[k].1)
@@ -453,6 +465,8 @@ pub(super) fn refine_and_verify(
             seed.translation.z,
             world_se3_camera,
         );
+        let mut priors = priors;
+        if std::env::var_os("RV_ORACLE").is_some() && let Some(t) = RV_TRUTH.lock().unwrap().as_ref() { priors.push(t.0); }
         refine_from(priors, &mut refined);
     }
     // A near-symmetric model (the snowflake's six arms) must have every near-symmetric copy of
@@ -520,19 +534,27 @@ pub(super) fn refine_and_verify(
     // by another one, the verdict below refuses the first. Between two places the odds mean nothing.
     let mut supports: Vec<OnceCell<CheckedEdges>> =
         refined.iter().map(|_| OnceCell::new()).collect();
-    let judged = first_unbeaten(refined.len(), |j, i| {
+    let judged = if std::env::var_os("RV_NOH113").is_some() { None } else { first_unbeaten(refined.len(), |j, i| {
         let (a, b) = (&refined[j].0, &refined[i].0);
         let at = |k: usize| supports[k].get_or_init(|| support_of(&refined[k].0.camera_se3_object));
         distinct_from(b, a)
             && apart_m(&a.camera_se3_object, &b.camera_se3_object) < beside_m
             && odds_against(&at(j).inside, &at(i).inside, apart_px(&b.camera_se3_object))
                 >= cfg.min_choice_log10_odds
-    });
+    }) };
     if let Some(first) = judged {
         refined[..=first].rotate_right(1);
         supports[..=first].rotate_right(1);
     }
 
+    if std::env::var_os("RV_DUMP").is_some() && let Some((t, sy)) = RV_TRUTH.lock().unwrap().as_ref() {
+        for (k, (o, m)) in refined.iter().enumerate() {
+            let (mm, deg) = sy.iter().map(|s| { let d = (t * s).inverse() * o.camera_se3_object; (d.translation.vector.norm() * 1e3, d.rotation.angle().to_degrees()) }).min_by(|a, b| a.1.total_cmp(&b.1)).unwrap();
+            let up = world_se3_camera.rotation * (o.camera_se3_object.translation.vector - t.translation.vector) * 1e3;
+            println!("RVC {k} mm {mm:.2} deg {deg:.2} dz {:.2} misses {m} inl {:.3} res {:.3} view {:.3} {:?}", up.z, o.inlier_ratio, o.residual_px, o.in_view_ratio, o.state);
+        }
+        println!("RVJ judged {judged:?}");
+    }
     let Some((mut best, best_misses)) = refined.first().cloned() else {
         return ObjectDetectOutcome {
             best: None,
diff --git a/crates/vg-sim/src/cell/mod.rs b/crates/vg-sim/src/cell/mod.rs
index 2d0ef80..d29ec49 100644
--- a/crates/vg-sim/src/cell/mod.rs
+++ b/crates/vg-sim/src/cell/mod.rs
@@ -344,13 +344,15 @@ impl LightPanelSpec {
     }
 }
 
+fn rv3(name: &str, d: f64) -> f64 { std::env::var(name).ok().and_then(|v| v.parse().ok()).unwrap_or(d) }
+
 impl AppearanceSpec {
     /// What the renderer uses: this light, table and floor, with its own part and exposure.
     pub(crate) fn for_renderer(&self) -> CellAppearance {
         CellAppearance {
             light: AreaLight {
-                table_se3_light: self.light.table_se3_light(),
-                size_m: self.light.size_m,
+                table_se3_light: Isometry3::from_parts(Translation3::new(rv3("RV_LX", self.light.position_m[0]), rv3("RV_LY", self.light.position_m[1]), rv3("RV_LZ", self.light.position_m[2])), self.light.table_se3_light().rotation),
+                size_m: [rv3("RV_SX", self.light.size_m[0]), rv3("RV_SY", self.light.size_m[1])],
                 samples: self.light.samples,
             },
             ambient_frac: self.ambient_fraction,
diff --git a/crates/vg-studies/src/object_follow_study.rs b/crates/vg-studies/src/object_follow_study.rs
index 694525d..f8591da 100644
--- a/crates/vg-studies/src/object_follow_study.rs
+++ b/crates/vg-studies/src/object_follow_study.rs
@@ -182,7 +182,7 @@ pub fn run_cold_start_study(
         );
     let half = spec.detect_half_extent_mm * 1e-3;
     let hint = SupportPlaneHint {
-        world_z_m: hint_station.translation.vector.z,
+        world_z_m: hint_station.translation.vector.z + rv("RV_DZ") * 1e-3,
         search_center_m: [
             hint_station.translation.vector.x,
             hint_station.translation.vector.y,
@@ -203,7 +203,7 @@ pub fn run_cold_start_study(
         let shift = assumed_table.rotation * Vector3::new(dx * 1e-3, dy * 1e-3, 0.0);
         let truth = Isometry3::from_parts(
             Translation3::from(station.translation.vector + shift),
-            UnitQuaternion::from_axis_angle(&up, dyaw.to_radians()) * station.rotation,
+            UnitQuaternion::from_axis_angle(&up, dyaw.to_radians()) * station.rotation * UnitQuaternion::from_axis_angle(&Vector3::x_axis(), rv("RV_TILT").to_radians()),
         );
         let (cam, in_view) = match config.in_view {
             None => (cam, None),
@@ -238,6 +238,9 @@ pub fn run_cold_start_study(
                 (img, Some([gap_mm, apart_mm]))
             }
         };
+        *vg_perception::RV_TRUTH.lock().unwrap() = Some((cam.inverse() * truth, model.symmetry_transforms().to_vec()));
+        if std::env::var_os("RV_DUMP").is_some() { println!("RVS {seed}"); }
+        if std::env::var_os("RV_DUMP").is_some() { let c = CameraProjection::new(&eih)?; let q = cam.inverse() * truth * nalgebra::Point3::new(0.0, 0.045, 0.0); let u = c.project(&q.coords); println!("RVT {seed} {:?} {}", u, u.is_some_and(|u| c.inside(u, 3.0))); }
         let det = detect_object_pose(
             &img,
             cell.assumed_calibration(),
@@ -302,6 +305,8 @@ pub fn run_cold_start_study(
     })
 }
 
+fn rv(name: &str) -> f64 { std::env::var(name).ok().and_then(|v| v.parse().ok()).unwrap_or(0.0) }
+
 /// Pose of a second part in the frame of the first: turned by `yaw` and brought in along
 /// `direction` until the outlines seen from above are `gap_m` apart.
 fn part_beside(model: &ObjectModel, gap_m: f64, direction: f64, yaw: f64) -> Isometry3<f64> {
```
