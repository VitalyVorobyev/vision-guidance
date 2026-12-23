//! Refinement and verification of the search's hypotheses: each seed refined by the tracker,
//! re-checked with dense edge samples (without those a predicted occluder hides), ranked,
//! and the ambiguity verdict.

use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};
use vg_core::{AssumedCalibration, CameraCalibration, ObjectModel, ObjectTrackState};
use vision_metrology::Image;

use super::covariance::{ModelTolerance, widen};
use super::edges::{
    expected_polarity, image_normal, search_normal, visible_samples_masked, with_polarity,
};
use super::search::{ObjectSearchResult, detection_samples, oriented_distance};
use super::tracker::track_with_cam_masked;
use super::{
    Cam, DETECT_CANDIDATES, DetectFrame, DetectHypothesis, ObjectDetectOutcome, ObjectTrackOutcome,
    ObjectTrackerConfig, OcclusionMask, WEAK_YAW_DISTINCT_DEG, WEAK_YAW_EDGE_FRACTION,
    WEAK_YAW_TURN_REFINED, WEAK_YAW_TURN_STEPS,
};
use crate::error::Result;

/// Dense check of a solved pose: `(visible samples, samples without an image edge within
/// `verify_tolerance_px`, samples inside the image that a predicted occluder of `mask` hides
/// and that are therefore not checked)`.
fn verify_misses_masked(
    img: &Image<u8>,
    cam: &Cam,
    model: &ObjectModel,
    pose: &Isometry3<f64>,
    cfg: &ObjectTrackerConfig,
    mask: Option<&OcclusionMask>,
) -> (usize, usize, usize) {
    let dense = ObjectTrackerConfig {
        sample_spacing_px: cfg.verify_spacing_px,
        max_samples: 4000,
        ..*cfg
    };
    let (samples, _, masked) = visible_samples_masked(model, cam, pose, &dense, mask);
    let n_masked = masked.iter().filter(|&&u| cam.inside(u, 3.0)).count();
    let tol = ModelTolerance::of(model, cam.focal_px(), pose);
    let tolerance_px = widen(cfg.verify_tolerance_px, tol.px);
    let mut misses = 0;
    let mut n = 0;
    for smp in &samples {
        let xc = pose.transform_vector(&smp.x_obj) + pose.translation.vector;
        let tc = pose.transform_vector(&smp.tangent_obj);
        let Some((u, normal)) = image_normal(cam, &xc, &tc) else {
            continue;
        };
        if !cam.inside(u, 3.0) {
            continue;
        }
        n += 1;
        let bright_c = smp.bright_obj.map(|b| pose.transform_vector(&b));
        let polarity = expected_polarity(cam, &xc, bright_c, u, normal);
        let cands = with_polarity(
            search_normal(img, u, normal, tolerance_px + 1.0, cfg.min_gradient),
            polarity,
        );
        if !cands.iter().any(|c| c.0.abs() <= tolerance_px) {
            misses += 1;
        }
    }
    (n, misses, n_masked)
}

/// `pose` turned about the model's `+Z` to the [`WEAK_YAW_TURN_REFINED`] yaws of the whole turn
/// at which the model's edges lie closest to image edges, best first. Hidden edges are not left
/// out and predicted occluders are not masked: this only picks where the tracker starts.
fn best_yaws(
    img: &Image<u8>,
    cam: &Cam,
    model: &ObjectModel,
    pose: &Isometry3<f64>,
    cfg: &ObjectTrackerConfig,
) -> Vec<Isometry3<f64>> {
    let edges = oriented_distance(img, cfg.min_gradient * 1.5);
    let samples = detection_samples(model, 2e-3);
    let turned = |k: usize| {
        let angle = std::f64::consts::TAU * k as f64 / f64::from(WEAK_YAW_TURN_STEPS);
        pose * UnitQuaternion::from_axis_angle(&Vector3::z_axis(), angle)
    };
    let mean_cost = |pose: &Isometry3<f64>| {
        let (mut sum, mut n) = (0.0, 0);
        for s in &samples {
            let xc = pose.transform_vector(&s.x_obj) + pose.translation.vector;
            let tc = pose.transform_vector(&s.tangent_obj);
            let ahead = xc + tc * (1e-3 / tc.norm().max(1e-12));
            let (Some(u), Some(v)) = (cam.project(&xc), cam.project(&ahead)) else {
                continue;
            };
            if cam.inside(u, 3.0) {
                sum += f64::from(edges.cost(u, (v[1] - u[1]).atan2(v[0] - u[0])));
                n += 1;
            }
        }
        if n == 0 {
            f64::INFINITY
        } else {
            sum / f64::from(n)
        }
    };
    let n = WEAK_YAW_TURN_STEPS as usize;
    let cost: Vec<f64> = (0..n).map(|k| mean_cost(&turned(k))).collect();
    let mut minima: Vec<usize> = (0..n)
        .filter(|&k| cost[k] <= cost[(k + 1) % n] && cost[k] <= cost[(k + n - 1) % n])
        .collect();
    minima.sort_by(|&a, &b| cost[a].total_cmp(&cost[b]));
    minima.truncate(WEAK_YAW_TURN_REFINED);
    minima.into_iter().map(turned).collect()
}

/// The verification half of [`detect_object_pose`](super::detect_object_pose): refine every seed with the tracker,
/// re-check each refined pose against dense model-edge samples, test the near-symmetric
/// copies of the best pose of a near-cyclic model, rank, and decide whether the best is a
/// clear winner (see the module docs).
///
/// # Errors
/// Propagates camera-model construction errors.
pub fn refine_and_verify_object_pose(
    img: &Image<u8>,
    assumed: &AssumedCalibration,
    model: &ObjectModel,
    world_se3_camera: &Isometry3<f64>,
    search: &ObjectSearchResult,
    cfg: &ObjectTrackerConfig,
) -> Result<ObjectDetectOutcome> {
    refine_and_verify_object_pose_in(
        img,
        &assumed.inner().eye_in_hand,
        model,
        world_se3_camera,
        search,
        cfg,
    )
}

/// [`refine_and_verify_object_pose`] for an arbitrary camera (see [`track_object_pose_in`](super::track_object_pose_in)).
///
/// # Errors
/// Propagates camera-model construction errors.
pub fn refine_and_verify_object_pose_in(
    img: &Image<u8>,
    camera: &CameraCalibration,
    model: &ObjectModel,
    world_se3_camera: &Isometry3<f64>,
    search: &ObjectSearchResult,
    cfg: &ObjectTrackerConfig,
) -> Result<ObjectDetectOutcome> {
    refine_and_verify_object_pose_filtered_in(
        img,
        camera,
        model,
        world_se3_camera,
        search,
        cfg,
        &mut |_| true,
    )
}

/// [`refine_and_verify_object_pose`] with an extra acceptance test on every refined pose
/// (for example an appearance identity check): refined hypotheses that `accept` rejects are
/// dropped *before* ranking, the runner-up and the ambiguity verdict, so a rejected
/// lookalike neither wins nor makes the accepted best ambiguous. With an `accept` that
/// returns `true` for everything it is exactly [`refine_and_verify_object_pose`].
///
/// # Errors
/// Propagates camera-model construction errors.
pub fn refine_and_verify_object_pose_filtered(
    img: &Image<u8>,
    assumed: &AssumedCalibration,
    model: &ObjectModel,
    world_se3_camera: &Isometry3<f64>,
    search: &ObjectSearchResult,
    cfg: &ObjectTrackerConfig,
    accept: &mut dyn FnMut(&ObjectTrackOutcome) -> bool,
) -> Result<ObjectDetectOutcome> {
    refine_and_verify_object_pose_filtered_in(
        img,
        &assumed.inner().eye_in_hand,
        model,
        world_se3_camera,
        search,
        cfg,
        accept,
    )
}

/// [`refine_and_verify_object_pose_filtered`] for an arbitrary camera (see
/// [`track_object_pose_in`](super::track_object_pose_in)).
///
/// # Errors
/// Propagates camera-model construction errors.
pub fn refine_and_verify_object_pose_filtered_in(
    img: &Image<u8>,
    camera: &CameraCalibration,
    model: &ObjectModel,
    world_se3_camera: &Isometry3<f64>,
    search: &ObjectSearchResult,
    cfg: &ObjectTrackerConfig,
    accept: &mut dyn FnMut(&ObjectTrackOutcome) -> bool,
) -> Result<ObjectDetectOutcome> {
    let frame = DetectFrame::new(img, camera, model, world_se3_camera, cfg, None)?;
    Ok(refine_and_verify(&frame, search, accept))
}

/// The refinement and verification of [`refine_and_verify_object_pose_filtered_in`]. With
/// predicted occluders (`frame.mask`, G8) each seed is refined by the masked tracker and
/// verified on the unmasked dense samples only: a refined pose the occluders make blind
/// (`occluded`) cannot be verified and is dropped (and counted in
/// [`ObjectDetectOutcome::occluded_refinements`]), and the hidden samples of a partly masked
/// pose are charged a pessimistic miss rate ([`masked_rank_misses`]) so a hypothesis does not
/// win by hiding behind the robot. Without a mask this is exactly the unmasked refinement.
#[allow(clippy::too_many_lines)]
pub(super) fn refine_and_verify(
    frame: &DetectFrame<'_>,
    search: &ObjectSearchResult,
    accept: &mut dyn FnMut(&ObjectTrackOutcome) -> bool,
) -> ObjectDetectOutcome {
    let &DetectFrame {
        img,
        ref cam,
        model,
        world_se3_camera,
        cfg,
        mask,
    } = frame;
    let cam_se3_world = world_se3_camera.inverse();
    let hypotheses = search.hypotheses;
    let track = |prior: &Isometry3<f64>, cfg: &ObjectTrackerConfig, passes: usize| {
        track_with_cam_masked(img, cam, model, prior, cfg, passes, mask)
    };
    let misses_of = |pose: &Isometry3<f64>| -> usize {
        let (n, misses, n_masked) = verify_misses_masked(img, cam, model, pose, cfg, mask);
        masked_rank_misses(n, misses, n_masked)
    };
    // A refinement the occluders leave blind cannot be verified: it is counted and dropped
    // before the (dense, costly) verification.
    let mut n_occluded = 0_usize;
    let mut refined: Vec<(ObjectTrackOutcome, usize)> = Vec::new();
    for world_se3_obj in &search.seeds_world_se3_object {
        let prior = cam_se3_world * world_se3_obj;
        let out = track(&prior, cfg, cfg.passes);
        if out.occluded {
            n_occluded += 1;
        } else {
            let misses = misses_of(&out.camera_se3_object);
            refined.push((out, misses));
        }
    }
    let mut n_refined = search.seeds_world_se3_object.len();
    // Rank by unexplained model edges (dense), then by the tracker score.
    let rank = |v: &mut Vec<(ObjectTrackOutcome, usize)>| {
        v.sort_by(|a, b| a.1.cmp(&b.1).then(b.0.score().total_cmp(&a.0.score())));
    };
    rank(&mut refined);
    // A near-symmetric model (the snowflake's six arms) must have every near-symmetric copy of
    // the best pose tested explicitly: only the small symmetry-breaking feature tells them
    // apart, and the chamfer top-k need not contain the right one.
    if let vg_core::ObjectSymmetry::None {
        near_cyclic: Some(n),
    } = model.symmetry
        && n > 1
        && let Some((best, _)) = refined.first().cloned()
    {
        let tight = ObjectTrackerConfig {
            search_radius_px: cfg.refine_radius_px * 2.0,
            ..*cfg
        };
        for k in 1..n {
            let rot = UnitQuaternion::from_axis_angle(
                &Vector3::z_axis(),
                std::f64::consts::TAU * f64::from(k) / f64::from(n),
            );
            let prior =
                best.camera_se3_object * Isometry3::from_parts(Translation3::identity(), rot);
            let out = track(&prior, &tight, 2);
            if out.occluded {
                n_occluded += 1;
            } else {
                let misses = misses_of(&out.camera_se3_object);
                refined.push((out, misses));
            }
            n_refined += 1;
        }
        rank(&mut refined);
    }
    // A part whose yaw only a few details pin (a near body of revolution: most edges slide
    // along themselves when it turns) converges to any wrong yaw as readily as to the right one,
    // and the tracker's search radius does not reach the details. Its position is right all the
    // same, so the whole turn is tested there.
    let weak_yaw = model
        .yaw_edge_fraction
        .is_some_and(|f| f < WEAK_YAW_EDGE_FRACTION);
    if weak_yaw && let Some((best, _)) = refined.first().cloned() {
        let tight = ObjectTrackerConfig {
            search_radius_px: cfg.refine_radius_px * 2.0,
            ..*cfg
        };
        for prior in best_yaws(img, cam, model, &best.camera_se3_object, cfg) {
            let out = track(&prior, &tight, 2);
            if out.occluded {
                n_occluded += 1;
            } else {
                let misses = misses_of(&out.camera_se3_object);
                refined.push((out, misses));
            }
            n_refined += 1;
        }
        rank(&mut refined);
    }
    refined.retain(|(o, _)| accept(o));

    let Some((mut best, best_misses)) = refined.first().cloned() else {
        return ObjectDetectOutcome {
            best: None,
            candidates: Vec::new(),
            runner_up_score: 0.0,
            best_misses: 0,
            runner_up_misses: None,
            ambiguous: false,
            hypotheses,
            refined: n_refined,
            occluded_refinements: n_occluded,
        };
    };
    let sym = model.symmetry_transforms();
    // Two poses a few degrees apart are the same detection, unless the yaw is weakly pinned:
    // then a competing yaw is exactly the alternative the verdict must weigh.
    let distinct_deg = if weak_yaw {
        WEAK_YAW_DISTINCT_DEG
    } else {
        10.0
    };
    let distinct_from = |a: &ObjectTrackOutcome, o: &ObjectTrackOutcome| {
        sym.iter().all(|s| {
            let d = (a.camera_se3_object * s).inverse() * o.camera_se3_object;
            d.translation.vector.norm() > 0.005 || d.rotation.angle() > distinct_deg.to_radians()
        })
    };
    let distinct = |o: &ObjectTrackOutcome| distinct_from(&best, o);
    let mut candidates: Vec<DetectHypothesis> = Vec::with_capacity(DETECT_CANDIDATES);
    for (o, misses) in &refined {
        if candidates.len() < DETECT_CANDIDATES
            && candidates.iter().all(|c| distinct_from(&c.outcome, o))
        {
            candidates.push(DetectHypothesis {
                outcome: o.clone(),
                misses: *misses,
            });
        }
    }
    let runner = refined.iter().skip(1).find(|(o, _)| distinct(o));
    let runner_up_score = runner.map_or(0.0, |(o, _)| o.score());
    let runner_up_misses = runner.map(|(_, m)| *m);
    // Paired evidence: the hypotheses share most samples (and their misses), so the gap in
    // unexplained edges is what separates them.
    // A best fit that does not track cleanly (few inliers, high residual) sits in a local
    // minimum near the object: not a confident detection either.
    let ambiguous = best.state != ObjectTrackState::Tracked
        || runner_up_misses.is_some_and(|rm| rm < best_misses + cfg.ambiguity_min_miss_gap);
    best.state = ObjectTrackState::Detecting;
    ObjectDetectOutcome {
        best: Some(best),
        candidates,
        runner_up_score,
        best_misses,
        runner_up_misses,
        ambiguous,
        hypotheses,
        refined: n_refined,
        occluded_refinements: n_occluded,
    }
}

/// Two-sided 95 % normal quantile of the Wilson bound in [`masked_rank_misses`].
const MASKED_MISS_RATE_Z: f64 = 1.96;

/// Upper end of the Wilson score interval (`z` = [`MASKED_MISS_RATE_Z`]) of a miss rate with
/// `misses` of `n` samples (`n > 0`).
fn wilson_upper(misses: usize, n: usize) -> f64 {
    let (k, n) = (misses as f64, n as f64);
    let z2 = MASKED_MISS_RATE_Z * MASKED_MISS_RATE_Z;
    let p = k / n;
    let centre = p + z2 / (2.0 * n);
    let half = MASKED_MISS_RATE_Z * (p * (1.0 - p) / n + z2 / (4.0 * n * n)).sqrt();
    ((centre + half) / (1.0 + z2 / n)).min(1.0)
}

/// Rank key of a verified pose with `n` checked samples, `misses` of them without an image
/// edge, and `n_masked` samples a predicted occluder hid (not checked):
///
/// `key = misses + ⌈n_masked · p⁺⌉`, with `p⁺` the upper end of the 95 % Wilson interval of
/// the visible miss rate `misses / n`.
///
/// Every hidden sample is charged a *pessimistic* miss rate: what the visible samples allow
/// at most, not their point estimate. Scaling the misses to the full count at the point
/// estimate (`misses · (n + n_masked) / n`) turns the key into a noisy rate and favours the
/// least visible hypothesis: a true pose with 1000 visible samples and 30 misses scores 30,
/// a wrong pose with 450 visible (550 hidden) and 10 clutter misses scores 23 and would win.
/// With the bound it scores 10 + ⌈550 · 0.040⌉ = 33 and the true pose ranks first; the fewer
/// samples a hypothesis shows, the wider its bound and the more its hidden part costs.
/// Without masked samples the key is exactly `misses` (the unmasked ranking); a pose with
/// nothing visible ranks last.
fn masked_rank_misses(n: usize, misses: usize, n_masked: usize) -> usize {
    if n_masked == 0 {
        misses
    } else if n == 0 {
        usize::MAX / 2
    } else {
        let charge = (n_masked as f64 * wilson_upper(misses, n)).ceil() as usize;
        misses + charge
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The review's example: a true pose with 1000 visible samples and 30 misses against a
    /// wrong one with 450 visible, 550 hidden behind the predicted robot and 10 clutter misses.
    /// Scaling the misses at the point estimate ranked the wrong one first (23 < 30); the
    /// Wilson-bound charge ranks the true one first.
    #[test]
    fn a_mostly_hidden_hypothesis_does_not_outrank_a_visible_one() {
        let truth = masked_rank_misses(1000, 30, 0);
        let wrong = masked_rank_misses(450, 10, 550);
        assert_eq!(truth, 30);
        let point_estimate = (10_usize * (450 + 550)).div_ceil(450);
        assert_eq!(point_estimate, 23, "the old key");
        assert!(wrong > truth, "{wrong} vs {truth}");
        assert_eq!(wrong, 10 + 23, "10 + ⌈550 · 0.0404⌉");
        // Without masked samples the key is the plain count (the unmasked ranking).
        for (n, m) in [(0, 0), (1, 0), (100, 7), (4000, 4000)] {
            assert_eq!(masked_rank_misses(n, m, 0), m);
        }
        // Nothing visible: last.
        assert_eq!(masked_rank_misses(0, 0, 100), usize::MAX / 2);
        // The fewer samples a pose shows, the more each hidden one costs.
        assert!(masked_rank_misses(100, 0, 900) > masked_rank_misses(900, 0, 100));
    }

    #[test]
    fn wilson_upper_bound_of_a_miss_rate() {
        // 10 of 450: 2.2 % observed, 4.0 % at most.
        let u = wilson_upper(10, 450);
        assert!((u - 0.0404).abs() < 5e-4, "{u}");
        assert!(wilson_upper(0, 50) > 0.05 && wilson_upper(0, 50) < 0.08);
        assert!((wilson_upper(50, 50) - 1.0).abs() < 1e-12);
        assert!(wilson_upper(30, 1000) > 0.03);
    }
}
