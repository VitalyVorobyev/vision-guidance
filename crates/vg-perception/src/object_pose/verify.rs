//! Refinement and verification of the search's hypotheses: each seed refined by the tracker,
//! re-checked with dense edge samples (without those a predicted occluder hides), ranked,
//! and the ambiguity verdict.

use std::cell::OnceCell;
use std::collections::HashMap;

use nalgebra::{Isometry3, Rotation2, Translation3, UnitQuaternion, Vector2, Vector3};
use vg_core::{
    AssumedCalibration, CameraCalibration, ObjectDetectRefusal, ObjectModel, ObjectTrackState,
};
use vision_metrology::Image;

use super::covariance::{ModelTolerance, widen};
use super::edges::{
    Sample, expected_polarity, image_normal, search_normal, visible_samples_masked, with_polarity,
};
use super::look_again::CENTRE_ERROR_M;
use super::search::{ObjectSearchResult, OrientedDistance, detection_samples, oriented_distance};
use super::tracker::track_with_cam_masked;
use super::{
    Cam, DETECT_CANDIDATES, DetectFrame, DetectHypothesis, ObjectDetectOutcome, ObjectTrackOutcome,
    ObjectTrackerConfig, OcclusionMask, PLANE_START_HALF_HEIGHT_M, PLANE_START_HALF_M,
    PLANE_START_HEIGHT_STEP_M, PLANE_START_STEP_M, WEAK_YAW_DISTINCT_DEG, WEAK_YAW_EDGE_FRACTION,
    WEAK_YAW_TURN_REFINED, WEAK_YAW_TURN_STEPS, least_distance_of_two_parts_m, near_cyclic_order,
};
use crate::error::Result;

/// A dense model-edge sample inside the image.
#[derive(Clone, Copy)]
pub(super) struct EdgeSupport {
    pub(super) px: [f64; 2],
    /// An image edge lies within `verify_tolerance_px`.
    pub(super) supported: bool,
}

/// Dense check of a solved pose.
struct CheckedEdges {
    /// The visible samples in the image.
    inside: Vec<EdgeSupport>,
    /// Where the visible samples outside the image lie.
    outside: Vec<[f64; 2]>,
    /// Samples in the image that a predicted occluder hides.
    n_hidden: usize,
}

/// Check the visible samples of a solved pose against the image's edges.
fn edge_support(
    img: &Image<u8>,
    cam: &Cam,
    model: &ObjectModel,
    pose: &Isometry3<f64>,
    cfg: &ObjectTrackerConfig,
    mask: Option<&OcclusionMask>,
) -> CheckedEdges {
    let dense = cfg.for_verification();
    let (samples, _, masked) = visible_samples_masked(model, cam, pose, &dense, mask);
    let n_hidden = masked.iter().filter(|&&u| cam.inside(u, 3.0)).count();
    let tol = ModelTolerance::of(model, cam.focal_px(), pose);
    let tolerance_px = widen(cfg.verify_tolerance_px, tol.px);
    let mut inside = Vec::with_capacity(samples.len());
    let mut outside = Vec::new();
    for smp in &samples {
        let xc = pose.transform_vector(&smp.x_obj) + pose.translation.vector;
        let tc = pose.transform_vector(&smp.tangent_obj);
        let Some((u, normal)) = image_normal(cam, &xc, &tc) else {
            continue;
        };
        if !cam.inside(u, 3.0) {
            outside.push(u);
            continue;
        }
        let bright_c = smp.bright_obj.map(|b| pose.transform_vector(&b));
        let polarity = expected_polarity(cam, &xc, bright_c, u, normal);
        let cands = with_polarity(
            search_normal(img, u, normal, tolerance_px + 1.0, cfg.min_gradient),
            polarity,
        );
        inside.push(EdgeSupport {
            px: u,
            supported: cands.iter().any(|c| c.0.abs() <= tolerance_px),
        });
    }
    CheckedEdges {
        inside,
        outside,
        n_hidden,
    }
}

/// Share of a right pose's edges that have support in the image, and the share that a wrong pose's
/// edges have by chance. On renders of the three built-in parts the edges that set a right pose
/// apart had 72 to 90 % (mean per part), those of its rivals 0 to 12 %, at most 27 %.
const SUPPORT_IF_RIGHT: f64 = 0.7;
const SUPPORT_BY_CHANCE: f64 = 0.25;
/// Neighbouring samples gain and lose support together. The counts of the same renders scatter
/// 1.6 to 5.7 times as much as those of independent samples would.
const SAMPLES_PER_INDEPENDENT_ONE: f64 = 4.0;
/// A pose beside the best one is a second part from this share of supported edges on. In clutter
/// real second parts had more and places without one less (ADR 0016).
const SECOND_PART_SUPPORT: f64 = 0.65;

/// The edges that one pose has and another one does not have.
#[derive(Clone, Copy)]
struct TellingEdges {
    n: usize,
    supported: usize,
}

impl TellingEdges {
    /// log10 of the odds that the pose is there rather than not. 0 without telling edges.
    fn log10_odds(self) -> f64 {
        log10_odds_of(self.supported as f64, (self.n - self.supported) as f64)
    }

    /// Share of these edges with support. `None` without telling edges.
    fn support(self) -> Option<f64> {
        (self.n > 0).then(|| self.supported as f64 / self.n as f64)
    }
}

/// log10 of the odds that a pose is there of whose telling edges `supported` have support and
/// `missing` have none.
fn log10_odds_of(supported: f64, missing: f64) -> f64 {
    let with = (SUPPORT_IF_RIGHT / SUPPORT_BY_CHANCE).log10();
    let without = ((1.0 - SUPPORT_IF_RIGHT) / (1.0 - SUPPORT_BY_CHANCE)).log10();
    (supported * with + missing * without) / SAMPLES_PER_INDEPENDENT_ONE
}

/// The edges of `pose` that `other` does not have within `apart_px`.
fn telling_edges(pose: &[EdgeSupport], other: &[EdgeSupport], apart_px: f64) -> TellingEdges {
    let cell = |u: [f64; 2]| u.map(|x| (x / apart_px).floor() as i64);
    let mut others = HashMap::<[i64; 2], Vec<[f64; 2]>>::new();
    for s in other {
        others.entry(cell(s.px)).or_default().push(s.px);
    }
    let shared = |u: [f64; 2]| {
        let [i, j] = cell(u);
        (i - 1..=i + 1).any(|i| {
            (j - 1..=j + 1).any(|j| {
                others.get(&[i, j]).is_some_and(|near| {
                    near.iter()
                        .any(|v| (u[0] - v[0]).hypot(u[1] - v[1]) <= apart_px)
                })
            })
        })
    };
    let mut out = TellingEdges { n: 0, supported: 0 };
    for s in pose.iter().filter(|s| !shared(s.px)) {
        out.n += 1;
        out.supported += usize::from(s.supported);
    }
    out
}

/// log10 of the odds that `pose` is there rather than `other`, from the edges only one of them has.
fn odds_against(pose: &[EdgeSupport], other: &[EdgeSupport], apart_px: f64) -> f64 {
    telling_edges(pose, other, apart_px).log10_odds()
        - telling_edges(other, pose, apart_px).log10_odds()
}

/// log10 of the odds for a right `pose` against `other` with the share of supported edges that
/// each of them is expected to have.
pub(super) fn expected_log10_odds(
    pose: &[EdgeSupport],
    other: &[EdgeSupport],
    apart_px: f64,
) -> f64 {
    let odds = |edges: TellingEdges, share: f64| {
        let n = edges.n as f64;
        log10_odds_of(share * n, (1.0 - share) * n)
    };
    odds(telling_edges(pose, other, apart_px), SUPPORT_IF_RIGHT)
        - odds(telling_edges(other, pose, apart_px), SUPPORT_BY_CHANCE)
}

/// log10 of the odds for `pose` against `other` that the edges outside the image would add if they
/// were in it and all of them spoke for `pose`.
fn most_odds_outside(pose: &CheckedEdges, other: &CheckedEdges, apart_px: f64) -> f64 {
    let telling = |a: &CheckedEdges, b: &CheckedEdges, supported: bool| {
        let samples = |edges: &[[f64; 2]]| -> Vec<EdgeSupport> {
            edges
                .iter()
                .map(|&px| EdgeSupport { px, supported })
                .collect()
        };
        let all_of_b = [b.inside.clone(), samples(&b.outside)].concat();
        telling_edges(&samples(&a.outside), &all_of_b, apart_px).log10_odds()
    };
    telling(pose, other, true) - telling(other, pose, false)
}

/// The first of `n` poses that no other one beats. `None` if each is beaten.
fn first_unbeaten(n: usize, beats: impl Fn(usize, usize) -> bool) -> Option<usize> {
    (0..n).find(|&i| (0..n).all(|j| j == i || !beats(j, i)))
}

/// The model's edge samples laid over the distance map of the image's edges. Hidden edges are not
/// left out and predicted occluders are not masked: this only picks where the tracker starts.
struct EdgeOverlay<'a> {
    cam: &'a Cam,
    edges: OrientedDistance,
    samples: Vec<Sample>,
}

impl<'a> EdgeOverlay<'a> {
    fn new(img: &Image<u8>, cam: &'a Cam, model: &ObjectModel, cfg: &ObjectTrackerConfig) -> Self {
        Self {
            cam,
            edges: oriented_distance(img, cfg.min_gradient * 1.5),
            samples: detection_samples(model, 2e-3),
        }
    }

    /// Mean distance cost of the samples inside the image at `pose` (camera frame).
    fn cost(&self, pose: &Isometry3<f64>) -> f64 {
        let (mut sum, mut n) = (0.0, 0);
        for s in &self.samples {
            let xc = pose.transform_vector(&s.x_obj) + pose.translation.vector;
            let tc = pose.transform_vector(&s.tangent_obj);
            let ahead = xc + tc * (1e-3 / tc.norm().max(1e-12));
            let (Some(u), Some(v)) = (self.cam.project(&xc), self.cam.project(&ahead)) else {
                continue;
            };
            if self.cam.inside(u, 3.0) {
                sum += f64::from(self.edges.cost(u, (v[1] - u[1]).atan2(v[0] - u[0])));
                n += 1;
            }
        }
        if n == 0 {
            f64::INFINITY
        } else {
            sum / f64::from(n)
        }
    }

    /// `pose` turned about the model's `+Z` to the [`WEAK_YAW_TURN_REFINED`] yaws of the whole turn
    /// at which the model's edges lie closest to image edges, best first.
    fn best_yaws(&self, pose: &Isometry3<f64>) -> Vec<Isometry3<f64>> {
        let turned = |k: usize| {
            let angle = std::f64::consts::TAU * k as f64 / f64::from(WEAK_YAW_TURN_STEPS);
            pose * UnitQuaternion::from_axis_angle(&Vector3::z_axis(), angle)
        };
        let n = WEAK_YAW_TURN_STEPS as usize;
        let cost: Vec<f64> = (0..n).map(|k| self.cost(&turned(k))).collect();
        let mut minima: Vec<usize> = (0..n)
            .filter(|&k| cost[k] <= cost[(k + 1) % n] && cost[k] <= cost[(k + n - 1) % n])
            .collect();
        minima.sort_by(|&a, &b| cost[a].total_cmp(&cost[b]));
        minima.truncate(WEAK_YAW_TURN_REFINED);
        minima.into_iter().map(turned).collect()
    }

    /// `pose` set upright at the heights near `z_m` of the world at which the model's edges lie
    /// closer to image edges than at the heights next to them, each at its best place sideways. The
    /// steps sideways follow axes that lie at `axes_yaw_rad` in the world.
    fn near_support_plane(
        &self,
        pose: &Isometry3<f64>,
        z_m: f64,
        axes_yaw_rad: f64,
        world_se3_camera: &Isometry3<f64>,
    ) -> Vec<Isometry3<f64>> {
        let camera_se3_world = world_se3_camera.inverse();
        let at = world_se3_camera * pose;
        let x = at.rotation * Vector3::x();
        let upright = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), x.y.atan2(x.x));
        let axes = Rotation2::new(axes_yaw_rad);
        let steps = |half_m: f64, step_m: f64| {
            let n = (half_m / step_m).round() as i32;
            (-n..=n).map(move |k| f64::from(k) * step_m)
        };
        let best_at = |dz: f64| {
            steps(PLANE_START_HALF_M, PLANE_START_STEP_M)
                .flat_map(|dx| {
                    steps(PLANE_START_HALF_M, PLANE_START_STEP_M).map(move |dy| [dx, dy])
                })
                .map(|[dx, dy]| {
                    let xy = at.translation.vector.xy() + axes * Vector2::new(dx, dy);
                    let place = Translation3::new(xy.x, xy.y, z_m + dz);
                    let pose = camera_se3_world * Isometry3::from_parts(place, upright);
                    (self.cost(&pose), pose)
                })
                .min_by(|a, b| a.0.total_cmp(&b.0))
        };
        let by_height: Vec<(f64, Isometry3<f64>)> =
            steps(PLANE_START_HALF_HEIGHT_M, PLANE_START_HEIGHT_STEP_M)
                .filter_map(best_at)
                .collect();
        let cost = |k: usize| by_height.get(k).map_or(f64::INFINITY, |h| h.0);
        (0..by_height.len())
            .filter(|&k| cost(k) <= cost(k.wrapping_sub(1)) && cost(k) <= cost(k + 1))
            .map(|k| by_height[k].1)
            .collect()
    }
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
/// pose are charged a pessimistic miss rate ([`rank_misses`]) so a hypothesis does not
/// win by hiding behind the robot.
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
    let support_of = |pose: &Isometry3<f64>| edge_support(img, cam, model, pose, cfg, mask);
    let misses_of = |pose: &Isometry3<f64>| -> usize {
        let edges = support_of(pose);
        let misses = edges.inside.iter().filter(|s| !s.supported).count();
        let n_unseen = edges.outside.len() + edges.n_hidden;
        rank_misses(edges.inside.len(), misses, n_unseen)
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
    // Refine from more places close to a good pose, and rank again.
    let tight = ObjectTrackerConfig {
        search_radius_px: cfg.refine_radius_px * 2.0,
        ..*cfg
    };
    let mut refine_from =
        |priors: Vec<Isometry3<f64>>, refined: &mut Vec<(ObjectTrackOutcome, usize)>| {
            n_refined += priors.len();
            for prior in priors {
                let out = track(&prior, &tight, 2);
                if out.occluded {
                    n_occluded += 1;
                } else {
                    let misses = misses_of(&out.camera_se3_object);
                    refined.push((out, misses));
                }
            }
            rank(refined);
        };
    let overlay = EdgeOverlay::new(img, cam, model, cfg);
    // The tracker can take one edge of the part for the one above it, or the border of a shadow for
    // an edge, and settle a few millimetres off the support plane. The lowest cost near the plane
    // can lie at that wrong height as well, so each height that fits better than its neighbours
    // gets a start, and the ranking decides.
    if let (Some((best, _)), Some(seed)) = (refined.first(), search.seeds_world_se3_object.first())
    {
        let priors = overlay.near_support_plane(
            &best.camera_se3_object,
            seed.translation.z,
            search.axes_yaw_rad,
            world_se3_camera,
        );
        refine_from(priors, &mut refined);
    }
    // A near-symmetric model (the snowflake's six arms) must have every near-symmetric copy of
    // the best pose tested explicitly: only the small symmetry-breaking feature tells them
    // apart, and the chamfer top-k need not contain the right one.
    let near_cyclic = near_cyclic_order(model);
    let turn = |k: u32, n: u32| {
        UnitQuaternion::from_axis_angle(
            &Vector3::z_axis(),
            std::f64::consts::TAU * f64::from(k) / f64::from(n),
        )
    };
    if near_cyclic > 1
        && let Some((best, _)) = refined.first()
    {
        let copies = (1..near_cyclic)
            .map(|k| best.camera_se3_object * turn(k, near_cyclic))
            .collect();
        refine_from(copies, &mut refined);
    }
    // A part whose yaw only a few details pin (a near body of revolution: most edges slide
    // along themselves when it turns) converges to any wrong yaw as readily as to the right one,
    // and the tracker's search radius does not reach the details. Its position is right all the
    // same, so the whole turn is tested there.
    let weak_yaw = model
        .yaw_edge_fraction
        .is_some_and(|f| f < WEAK_YAW_EDGE_FRACTION);
    if weak_yaw && let Some((best, _)) = refined.first() {
        let yaws = overlay.best_yaws(&best.camera_se3_object);
        refine_from(yaws, &mut refined);
    }
    refined.retain(|(o, _)| accept(o));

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
    let beside_m = least_distance_of_two_parts_m(model);
    let apart_m = |a: &Isometry3<f64>, b: &Isometry3<f64>| {
        (a.translation.vector - b.translation.vector).norm()
    };
    // Closer than twice the tolerance, one image edge would support the edges of both poses.
    let apart_px = |pose: &Isometry3<f64>| {
        let tol = ModelTolerance::of(model, cam.focal_px(), pose);
        2.0 * widen(cfg.verify_tolerance_px, tol.px)
    };
    // The fewest missing edges can belong to a pose that lacks exactly the edges that would tell it
    // from the right one: those are few, and all others count too. So the first pose is judged only
    // if no other pose at this place beats it on the edges that differ. If each is beaten
    // by another one, the verdict below refuses the first. Between two places the odds mean nothing.
    let mut supports: Vec<OnceCell<CheckedEdges>> =
        refined.iter().map(|_| OnceCell::new()).collect();
    let judged = first_unbeaten(refined.len(), |j, i| {
        let (a, b) = (&refined[j].0, &refined[i].0);
        let at = |k: usize| supports[k].get_or_init(|| support_of(&refined[k].0.camera_se3_object));
        distinct_from(b, a)
            && apart_m(&a.camera_se3_object, &b.camera_se3_object) < beside_m
            && odds_against(&at(j).inside, &at(i).inside, apart_px(&b.camera_se3_object))
                >= cfg.min_choice_log10_odds
    });
    if let Some(first) = judged {
        refined[..=first].rotate_right(1);
        supports[..=first].rotate_right(1);
    }

    let Some((mut best, best_misses)) = refined.first().cloned() else {
        return ObjectDetectOutcome {
            best: None,
            candidates: Vec::new(),
            runner_up_score: 0.0,
            best_misses: 0,
            runner_up_misses: None,
            choice_log10_odds: None,
            other_place_support: None,
            refusal: None,
            needs_more_in_view: false,
            centre_agreed: false,
            hypotheses,
            refined: n_refined,
            occluded_refinements: n_occluded,
        };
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
    // Two poses of one part share most edges, and shared edges say nothing about which one is
    // right, so the odds come from the edges only one of them has. Few such edges cannot give high
    // odds, whatever they show.
    // Two parts can both be there, and then the odds mean nothing. A pose far enough away to be a
    // part of its own is one if its edges are in the image.
    let apart_px = apart_px(&best.camera_se3_object);
    let best_edges = support_of(&best.camera_se3_object);
    let mut choice_log10_odds: Option<f64> = None;
    let mut other_place_support: Option<f64> = None;
    // The edges outside the image could decide against every pose that ties with the best one.
    let mut ties_outside = true;
    // Largest distance between the centres of the best pose and of one that it does not beat.
    let mut centres_apart_m = 0.0_f64;
    let centre_of = |pose: &Isometry3<f64>| pose * model.center_obj_m();
    // The turned copies of a near-cyclic model count as they are: the tracker may have moved the
    // refined ones away.
    let copies = (1..near_cyclic).map(|k| best.camera_se3_object * turn(k, near_cyclic));
    let others = refined
        .iter()
        .zip(supports)
        .filter(|((o, _), _)| distinct(o))
        .map(|((o, _), support)| (o.camera_se3_object, support.into_inner()));
    for (other, support) in others.chain(copies.map(|pose| (pose, None))) {
        let edges = support.unwrap_or_else(|| support_of(&other));
        let theirs = telling_edges(&edges.inside, &best_edges.inside, apart_px);
        if apart_m(&other, &best.camera_se3_object) >= beside_m
            && let Some(share) = theirs.support()
        {
            other_place_support = Some(other_place_support.map_or(share, |s| s.max(share)));
        }
        let odds = telling_edges(&best_edges.inside, &edges.inside, apart_px).log10_odds()
            - theirs.log10_odds();
        if odds < cfg.min_choice_log10_odds {
            let at_most = odds + most_odds_outside(&best_edges, &edges, apart_px);
            ties_outside &= at_most >= cfg.min_choice_log10_odds;
            let apart = centre_of(&other) - centre_of(&best.camera_se3_object);
            centres_apart_m = centres_apart_m.max(apart.norm());
        }
        choice_log10_odds = Some(choice_log10_odds.map_or(odds, |o| o.min(odds)));
    }
    // A best fit that does not track cleanly (few inliers, high residual) sits in a local
    // minimum near the object: not a confident detection either.
    let refusal = if best.state != ObjectTrackState::Tracked {
        Some(ObjectDetectRefusal::FitUnclear)
    } else if other_place_support.is_some_and(|s| s >= SECOND_PART_SUPPORT) {
        Some(ObjectDetectRefusal::SecondPart)
    } else if choice_log10_odds.is_some_and(|o| o < cfg.min_choice_log10_odds) {
        Some(ObjectDetectRefusal::PosesTie)
    } else {
        None
    };
    let needs_more_in_view = match refusal {
        Some(ObjectDetectRefusal::FitUnclear) => best.in_view_ratio < cfg.degraded_in_view_ratio,
        Some(ObjectDetectRefusal::PosesTie) => ties_outside,
        Some(ObjectDetectRefusal::SecondPart) | None => false,
    };
    let tol = ModelTolerance::of(model, cam.focal_px(), &best.camera_se3_object);
    let fits = best.inlier_ratio >= cfg.degraded_inlier_ratio
        && best.residual_px <= widen(cfg.degraded_residual_px, tol.px)
        && best.state.is_usable();
    let one_part = other_place_support.is_none_or(|s| s < SECOND_PART_SUPPORT);
    let centre_agreed = refusal.is_some() && fits && one_part && centres_apart_m <= CENTRE_ERROR_M;
    best.state = ObjectTrackState::Detecting;
    ObjectDetectOutcome {
        best: Some(best),
        candidates,
        runner_up_score,
        best_misses,
        runner_up_misses,
        choice_log10_odds,
        other_place_support,
        refusal,
        needs_more_in_view,
        centre_agreed,
        hypotheses,
        refined: n_refined,
        occluded_refinements: n_occluded,
    }
}

/// Two-sided 95 % normal quantile of the Wilson bound in [`rank_misses`].
const UNSEEN_MISS_RATE_Z: f64 = 1.96;

/// Upper end of the Wilson score interval (`z` = [`UNSEEN_MISS_RATE_Z`]) of a miss rate with
/// `misses` of `n` samples (`n > 0`).
fn wilson_upper(misses: usize, n: usize) -> f64 {
    let (k, n) = (misses as f64, n as f64);
    let z2 = UNSEEN_MISS_RATE_Z * UNSEEN_MISS_RATE_Z;
    let p = k / n;
    let centre = p + z2 / (2.0 * n);
    let half = UNSEEN_MISS_RATE_Z * (p * (1.0 - p) / n + z2 / (4.0 * n * n)).sqrt();
    ((centre + half) / (1.0 + z2 / n)).min(1.0)
}

/// Rank key of a verified pose with `n` checked samples, `misses` of them without an image
/// edge, and `n_unseen` samples that were not checked, because a predicted occluder hid them or
/// they lie outside the image:
///
/// `key = misses + ⌈n_unseen · p⁺⌉`, with `p⁺` the upper end of the 95 % Wilson interval of
/// the visible miss rate `misses / n`.
///
/// Every unseen sample is charged a *pessimistic* miss rate: what the visible samples allow
/// at most, not their point estimate. Scaling the misses to the full count at the point
/// estimate (`misses · (n + n_unseen) / n`) turns the key into a noisy rate and favours the
/// least visible hypothesis: a true pose with 1000 visible samples and 30 misses scores 30,
/// a wrong pose with 450 visible (550 hidden) and 10 clutter misses scores 23 and would win.
/// With the bound it scores 10 + ⌈550 · 0.040⌉ = 33 and the true pose ranks first; the fewer
/// samples a hypothesis shows, the wider its bound and the more its unseen part costs. For the
/// same reason a pose does not win by lying mostly outside the image.
/// Without unseen samples the key is exactly `misses`; a pose with nothing visible ranks last.
fn rank_misses(n: usize, misses: usize, n_unseen: usize) -> usize {
    if n_unseen == 0 {
        misses
    } else if n == 0 {
        usize::MAX / 2
    } else {
        let charge = (n_unseen as f64 * wilson_upper(misses, n)).ceil() as usize;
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
        let truth = rank_misses(1000, 30, 0);
        let wrong = rank_misses(450, 10, 550);
        assert_eq!(truth, 30);
        let point_estimate = (10_usize * (450 + 550)).div_ceil(450);
        assert_eq!(point_estimate, 23, "the old key");
        assert!(wrong > truth, "{wrong} vs {truth}");
        assert_eq!(wrong, 10 + 23, "10 + ⌈550 · 0.0404⌉");
        // Without unseen samples the key is the plain count.
        for (n, m) in [(0, 0), (1, 0), (100, 7), (4000, 4000)] {
            assert_eq!(rank_misses(n, m, 0), m);
        }
        // Nothing visible: last.
        assert_eq!(rank_misses(0, 0, 100), usize::MAX / 2);
        // The fewer samples a pose shows, the more each hidden one costs.
        assert!(rank_misses(100, 0, 900) > rank_misses(900, 0, 100));
    }

    /// `n` samples in a row 2 px apart, `supported` of them with an image edge.
    fn row(y_px: f64, n: usize, supported: usize) -> Vec<EdgeSupport> {
        (0..n)
            .map(|i| EdgeSupport {
                px: [2.0 * i as f64, y_px],
                supported: i < supported,
            })
            .collect()
    }

    /// The odds come from the edges only one of two poses has, and grow with their number.
    #[test]
    fn only_edges_that_tell_two_poses_apart_give_odds() {
        let odds = |a: &[EdgeSupport], b: &[EdgeSupport]| {
            telling_edges(a, b, 3.0).log10_odds() - telling_edges(b, a, 3.0).log10_odds()
        };
        // A hundred supported edges in common, 2 px apart, say nothing.
        assert_eq!(odds(&row(0.0, 100, 100), &row(2.0, 100, 100)), 0.0);
        let with_tip = |tip_y: f64, n: usize, supported: usize| {
            [row(0.0, 100, 100), row(tip_y, n, supported)].concat()
        };
        // 16 edges that are there against 16 that are not: enough. Half as many are not.
        assert!(odds(&with_tip(50.0, 16, 16), &with_tip(90.0, 16, 0)) > 2.0);
        assert!(odds(&with_tip(50.0, 8, 8), &with_tip(90.0, 8, 0)) < 2.0);
        // Both there: no choice.
        assert!(odds(&with_tip(50.0, 24, 16), &with_tip(90.0, 24, 16)).abs() < 1e-9);
    }

    /// The first pose that no other one beats, in whatever order they stand. Three that beat each
    /// other in a circle have none.
    #[test]
    fn a_pose_that_another_one_beats_is_not_judged() {
        let judged = |order: &[char], pairs: &[(char, char)]| {
            first_unbeaten(order.len(), |j, i| pairs.contains(&(order[j], order[i])))
                .map(|k| order[k])
        };
        assert_eq!(judged(&['a', 'b', 'c'], &[]), Some('a'));
        let chain = [('c', 'b'), ('b', 'a')];
        for order in [['a', 'b', 'c'], ['b', 'a', 'c'], ['c', 'b', 'a']] {
            assert_eq!(judged(&order, &chain), Some('c'), "{order:?}");
        }
        assert_eq!(
            judged(&['a', 'b', 'c'], &[('a', 'b'), ('b', 'c'), ('c', 'a')]),
            None
        );
    }

    /// Two turns of a part share a body in the image and differ in one arm of `n` samples each.
    #[test]
    fn only_edges_outside_the_image_can_still_add_odds() {
        let turn = |arm_y_px: f64, n: usize, arm_outside: bool| {
            let arm = row(arm_y_px, n, 0);
            let (inside, outside) = if arm_outside {
                (Vec::new(), arm.iter().map(|s| s.px).collect())
            } else {
                (arm, Vec::new())
            };
            CheckedEdges {
                inside: [row(0.0, 100, 100), inside].concat(),
                outside,
                n_hidden: 0,
            }
        };
        let most =
            |n, outside| most_odds_outside(&turn(50.0, n, outside), &turn(90.0, n, outside), 3.0);
        assert!(most(40, true) > 2.0);
        // The arm is in the image, and something covers it.
        assert_eq!(most(40, false), 0.0);
        // Too few edges to decide, even in the image.
        assert!(most(8, true) < 2.0);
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
