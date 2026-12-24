//! G7 cold-start detection study: how often the detector finds a CAD-known workpiece from
//! a cold start, says "ambiguous", or is confidently wrong (`F26`, ADR 0016).
//!
//! Each trial places the workpiece of an object-follow scenario at a seeded random position
//! (±`placement_half_mm`) and yaw (any) on its platform around the scenario's station, renders
//! one tier B wrist image from the scenario's start camera over the station, and runs
//! `vg_perception::detect_object_pose` with the scenario's tracker settings and support-plane
//! hint, as the run mode does on its first frame. Truth only scores the result.

use anyhow::{Context, Result, bail};
use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};
use vg_core::{
    CameraCalibration, CameraProjection, DeterministicRng, EdgeChain, ObjectDetectRefusal,
    ObjectModel, WorkpieceLibrary, WorkpieceRef, visible_model_edge_samples,
};
use vg_eval::{
    ScenarioConfig, ScenarioId, object_follow_true_pose, render_object_follow_view,
    render_object_follow_view_with_second_part, scenario_workcell, wilson_interval_95,
    wilson_lower_95_one_sided,
};
use vg_perception::{SupportPlaneHint, detect_object_pose};
use vg_sim::{ObjectMotion, RayCache};

/// A detection is right when its pose is within these bounds of the truth (modulo symmetry).
pub const COLD_START_RIGHT_MM: f64 = 1.5;
/// See [`COLD_START_RIGHT_MM`].
pub const COLD_START_RIGHT_DEG: f64 = 1.0;

/// Largest gap to the part of [`ColdStartConfig::second_part`].
pub const SECOND_PART_GAP_MM: f64 = 10.0;

/// Ranges of [`LampChoice::Random`], in the table frame: the centre sideways of the table centre and
/// above it (m), and the side of the square panel (m), drawn evenly on a logarithmic scale.
pub const RANDOM_LAMP_SIDEWAYS_M: f64 = 0.9;
/// See [`RANDOM_LAMP_SIDEWAYS_M`].
pub const RANDOM_LAMP_HEIGHT_M: [f64; 2] = [0.5, 1.5];
/// See [`RANDOM_LAMP_SIDEWAYS_M`].
pub const RANDOM_LAMP_SIDE_M: [f64; 2] = [0.1, 1.0];
/// The lamp has its own random numbers, so a scene has the same placement and camera with any lamp.
const LAMP_STREAM: u64 = 0x6c61_6d70_0000_0000;

/// A light panel that faces down.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Lamp {
    /// Centre in the table frame (m).
    pub position_m: [f64; 3],
    /// Size (m).
    pub size_m: [f64; 2],
}

/// The lamp of the scenes, if it is not the one of the cell.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LampChoice {
    /// The same lamp in every scene.
    At(Lamp),
    /// Another lamp in each scene, above the table or beside it.
    Random,
}

impl LampChoice {
    fn for_scene(self, seed: u64) -> Lamp {
        match self {
            Self::At(lamp) => lamp,
            Self::Random => {
                let mut rng = DeterministicRng::new(seed ^ LAMP_STREAM);
                let side = RANDOM_LAMP_SIDEWAYS_M;
                let (x, y) = (
                    rng.uniform_range(-side, side),
                    rng.uniform_range(-side, side),
                );
                let z = rng.uniform_range(RANDOM_LAMP_HEIGHT_M[0], RANDOM_LAMP_HEIGHT_M[1]);
                let [least, most] = RANDOM_LAMP_SIDE_M.map(f64::ln);
                Lamp {
                    position_m: [x, y, z],
                    size_m: [rng.uniform_range(least, most).exp(); 2],
                }
            }
        }
    }
}

/// Configuration of [`run_cold_start_study`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ColdStartConfig {
    /// Object-follow scenario whose workpiece, camera, render and tracker settings are used.
    pub scenario: ScenarioId,
    /// Number of placements.
    pub trials: usize,
    /// Seed of trial 0; trial `k` uses `base_seed + k`.
    pub base_seed: u64,
    /// Half extent of the random placement around the station (mm, both axes).
    pub placement_half_mm: f64,
    /// Move the camera sideways, in a random direction, until a random share of the model's
    /// visible edges between these two is in its image. `None` leaves it over the station.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub in_view: Option<[f64; 2]>,
    /// Put a second part of the same shape beside the first one: random direction and yaw, gap 0 to
    /// [`SECOND_PART_GAP_MM`]. The value scales its albedo (1 = the same finish).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub second_part: Option<f64>,
    /// Another workpiece than the scenario's (built-in or local slug).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub asset: Option<WorkpieceRef>,
    /// Another lamp than the one of the cell.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lamp: Option<LampChoice>,
    /// The search assumes the support plane this much higher than it is (mm).
    #[serde(default, skip_serializing_if = "is_zero")]
    pub plane_error_mm: f64,
}

#[expect(
    clippy::trivially_copy_pass_by_ref,
    reason = "serde passes a reference"
)]
fn is_zero(x: &f64) -> bool {
    *x == 0.0
}

impl ColdStartConfig {
    /// Defaults for `scenario`: 50 trials from seed 6700, ±25 mm placement, the scenario's
    /// workpiece.
    #[must_use]
    pub const fn new(scenario: ScenarioId) -> Self {
        Self {
            scenario,
            trials: 50,
            base_seed: 6700,
            placement_half_mm: 25.0,
            in_view: None,
            second_part: None,
            asset: None,
            lamp: None,
            plane_error_mm: 0.0,
        }
    }
}

/// Outcome class of one cold start.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ColdStartOutcome {
    /// Not ambiguous and within the right-pose bounds.
    Right,
    /// The detector reported `Ambiguous` (or found no hypothesis): the run would keep looking.
    Ambiguous,
    /// Not ambiguous, but outside the bounds: a confident wrong pose.
    Wrong,
}

/// One cold-start trial.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ColdStartTrial {
    /// Trial index.
    pub trial: usize,
    /// Seed of the placement and the render noise.
    pub seed: u64,
    /// Placement offset from the station `[x mm, y mm, yaw deg]`.
    pub placement_mm_deg: [f64; 3],
    /// Share of the model's visible edges in the image at the true pose. Only with
    /// [`ColdStartConfig::in_view`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub in_view: Option<f64>,
    /// Gap to the second part and distance of the two origins (mm). Only with
    /// [`ColdStartConfig::second_part`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub second_part_mm: Option<[f64; 2]>,
    /// The lamp of this scene. Only with [`ColdStartConfig::lamp`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lamp: Option<Lamp>,
    /// Outcome.
    pub outcome: ColdStartOutcome,
    /// Why the detection was refused.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub refusal: Option<ObjectDetectRefusal>,
    /// The refusal comes from what lies outside the image
    /// ([`vg_perception::ObjectDetectOutcome::needs_more_in_view`]).
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub needs_more_in_view: bool,
    /// Highest share of supported edges at a place beside the best pose
    /// ([`vg_perception::ObjectDetectOutcome::other_place_support`]).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub other_place_support: Option<f64>,
    /// Error of the best hypothesis modulo symmetry (mm, deg), if any.
    pub error_mm_deg: Option<[f64; 2]>,
    /// Model samples with no image edge: best and runner-up hypothesis.
    pub misses: (usize, Option<usize>),
}

/// Report of [`run_cold_start_study`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ColdStartReport {
    /// Configuration used.
    pub config: ColdStartConfig,
    /// Workpiece.
    pub asset: WorkpieceRef,
    /// Right, ambiguous and wrong counts.
    pub right: usize,
    /// See `right`.
    pub ambiguous: usize,
    /// See `right`.
    pub wrong: usize,
    /// Two-sided Wilson 95 % interval of the right rate (%).
    pub right_ci95_pct: [f64; 2],
    /// One-sided Wilson 95 % upper bound of the confidently-wrong rate (%).
    pub wrong_upper_95_pct: f64,
    /// Every trial.
    pub trials: Vec<ColdStartTrial>,
}

/// Run the cold-start detection study, resolving the workpiece through `workpieces`.
///
/// # Errors
/// `config.scenario` is not an object-follow scenario, the workpiece is unknown, or
/// rendering / detection fails.
pub fn run_cold_start_study(
    config: &ColdStartConfig,
    workpieces: &WorkpieceLibrary,
) -> Result<ColdStartReport> {
    if config.trials == 0 {
        bail!("the cold-start study needs at least one trial");
    }
    let mut cfg = ScenarioConfig::preset(config.scenario);
    let spec = cfg
        .object_follow
        .as_mut()
        .with_context(|| format!("`{}` is not an object-follow scenario", cfg.id.slug()))?;
    if let Some(asset) = &config.asset {
        spec.asset = asset.clone();
    }
    let spec = spec.clone();
    let ObjectMotion::Rigid6Dof(motion) = cfg.object_motion else {
        bail!("object following needs a rigid6_dof object motion");
    };
    let model = &*workpieces.model(&spec.asset)?;
    let cell = scenario_workcell(vg_sim::Cell::built_in(), &cfg)?;
    let eih = cell.true_calibration().inner().eye_in_hand.clone();
    let cache = RayCache::build(&eih.params, eih.resolution)?;

    // The station pose at t = 0 and the start camera the run uses over it (goal pose; the
    // run's start offset is left out so every trial sees the station from the same place).
    let station = object_follow_true_pose(&cfg, &cell, 0.0)?;
    let cam = station * spec.goal.object_se3_cam(model);
    let assumed_table = cell.assumed_calibration().inner().world_se3_table;
    let hint_station = assumed_table
        * Translation3::new(
            cfg.initial_object_pose.x_m,
            cfg.initial_object_pose.y_m,
            motion.base_height_mm * 1e-3,
        );
    let half = spec.detect_half_extent_mm * 1e-3;
    let hint = SupportPlaneHint {
        world_z_m: hint_station.translation.vector.z + config.plane_error_mm * 1e-3,
        search_center_m: [
            hint_station.translation.vector.x,
            hint_station.translation.vector.y,
        ],
        search_half_extent_m: [half, half],
        axes_yaw_rad: assumed_table.rotation.euler_angles().2,
    };
    let up = assumed_table.rotation * Vector3::z_axis();

    let mut trials = Vec::with_capacity(config.trials);
    for k in 0..config.trials {
        let seed = config.base_seed + k as u64;
        let mut rng = DeterministicRng::new(seed);
        let dx = rng.uniform_range(-config.placement_half_mm, config.placement_half_mm);
        let dy = rng.uniform_range(-config.placement_half_mm, config.placement_half_mm);
        let dyaw = rng.uniform_range(0.0, 360.0);
        // Shift on the table plane and turn about the table normal through the object origin.
        let shift = assumed_table.rotation * Vector3::new(dx * 1e-3, dy * 1e-3, 0.0);
        let truth = Isometry3::from_parts(
            Translation3::from(station.translation.vector + shift),
            UnitQuaternion::from_axis_angle(&up, dyaw.to_radians()) * station.rotation,
        );
        let (cam, in_view) = match config.in_view {
            None => (cam, None),
            Some([least, most]) => {
                let share = rng.uniform_range(least, most);
                let direction = rng.uniform_range(0.0, std::f64::consts::TAU);
                let (cam, seen) = camera_that_sees(model, &eih, &cam, &truth, share, direction)?;
                (cam, Some(seen))
            }
        };
        let lamp = config.lamp.map(|choice| choice.for_scene(seed));
        let relit;
        let cell = match lamp {
            None => &cell,
            Some(l) => {
                let lit = vg_sim::Cell::built_in().with_light_panel(l.position_m, l.size_m)?;
                relit = scenario_workcell(&lit, &cfg)?;
                &relit
            }
        };
        let (img, second_part_mm) = match config.second_part {
            None => (
                render_object_follow_view(&cfg, cell, workpieces, &cache, &cam, &truth, &mut rng)?,
                None,
            ),
            Some(albedo_scale) => {
                let gap_mm = rng.uniform_range(0.0, SECOND_PART_GAP_MM);
                let direction = rng.uniform_range(0.0, std::f64::consts::TAU);
                let yaw = rng.uniform_range(0.0, std::f64::consts::TAU);
                let second = truth * part_beside(model, gap_mm * 1e-3, direction, yaw);
                let apart_mm = (second.translation.vector - truth.translation.vector).norm() * 1e3;
                let img = render_object_follow_view_with_second_part(
                    &cfg,
                    cell,
                    workpieces,
                    &cache,
                    &cam,
                    &truth,
                    (&second, albedo_scale),
                    &mut rng,
                )?;
                (img, Some([gap_mm, apart_mm]))
            }
        };
        let det = detect_object_pose(
            &img,
            cell.assumed_calibration(),
            model,
            &cam,
            &hint,
            &spec.tracker,
        )?;
        let truth_cam = cam.inverse() * truth;
        let error = det.best.as_ref().map(|b| {
            model
                .symmetry_transforms()
                .iter()
                .map(|s| {
                    let d = (truth_cam * s).inverse() * b.camera_se3_object;
                    [
                        d.translation.vector.norm() * 1e3,
                        d.rotation.angle().to_degrees(),
                    ]
                })
                .min_by(|a, b| a[1].total_cmp(&b[1]))
                .unwrap_or([f64::INFINITY; 2])
        });
        let outcome = match (det.ambiguous(), error) {
            (true, _) | (false, None) => ColdStartOutcome::Ambiguous,
            (false, Some([mm, deg])) if mm < COLD_START_RIGHT_MM && deg < COLD_START_RIGHT_DEG => {
                ColdStartOutcome::Right
            }
            (false, Some(_)) => ColdStartOutcome::Wrong,
        };
        trials.push(ColdStartTrial {
            trial: k,
            seed,
            placement_mm_deg: [dx, dy, dyaw],
            in_view,
            second_part_mm,
            lamp,
            outcome,
            refusal: det.refusal,
            needs_more_in_view: det.needs_more_in_view,
            other_place_support: det.other_place_support,
            error_mm_deg: error,
            misses: (det.best_misses, det.runner_up_misses),
        });
    }
    let count = |o: ColdStartOutcome| trials.iter().filter(|t| t.outcome == o).count();
    let (right, ambiguous, wrong) = (
        count(ColdStartOutcome::Right),
        count(ColdStartOutcome::Ambiguous),
        count(ColdStartOutcome::Wrong),
    );
    let n = trials.len();
    let ci = wilson_interval_95(right, n);
    Ok(ColdStartReport {
        config: config.clone(),
        asset: spec.asset.clone(),
        right,
        ambiguous,
        wrong,
        right_ci95_pct: [ci[0] * 100.0, ci[1] * 100.0],
        wrong_upper_95_pct: (1.0 - wilson_lower_95_one_sided(n - wrong, n)) * 100.0,
        trials,
    })
}

/// Pose of a second part in the frame of the first: turned by `yaw` and brought in along
/// `direction` until the outlines seen from above are `gap_m` apart.
fn part_beside(model: &ObjectModel, gap_m: f64, direction: f64, yaw: f64) -> Isometry3<f64> {
    const STEP_M: f64 = 1e-3;
    let points: Vec<Vector3<f64>> = model
        .edges
        .iter()
        .flat_map(EdgeChain::segments)
        .flat_map(|(a, b)| {
            let n = ((b - a).norm() / STEP_M).ceil().max(1.0) as usize;
            (0..n).map(move |i| a.lerp(&b, i as f64 / n as f64))
        })
        .collect();
    let turn = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), yaw);
    let turned: Vec<Vector3<f64>> = points.iter().map(|p| turn * p).collect();
    let at = |distance_m: f64| {
        Vector3::new(
            distance_m * direction.cos(),
            distance_m * direction.sin(),
            0.0,
        )
    };
    let free = |distance_m: f64| {
        let shift = at(distance_m);
        turned.iter().all(|p| {
            points
                .iter()
                .all(|q| (p + shift - q).xy().norm_squared() >= gap_m * gap_m)
        })
    };
    let mut distance_m = 2.0 * model.bounding_radius_m() + gap_m;
    while distance_m > STEP_M && free(distance_m - STEP_M) {
        distance_m -= STEP_M;
    }
    Isometry3::from_parts(Translation3::from(at(distance_m)), turn)
}

/// `world_se3_camera` moved along `direction` of its image plane until only about `share` of the
/// model's visible edges at the true pose lie in the image, and the share that do.
fn camera_that_sees(
    model: &ObjectModel,
    camera: &CameraCalibration,
    world_se3_camera: &Isometry3<f64>,
    world_se3_object: &Isometry3<f64>,
    share: f64,
    direction: f64,
) -> Result<(Isometry3<f64>, f64)> {
    let cam = CameraProjection::new(camera)?;
    let at = |distance_m: f64| {
        let moved = world_se3_camera
            * Translation3::new(
                distance_m * direction.cos(),
                distance_m * direction.sin(),
                0.0,
            );
        let camera_se3_object = moved.inverse() * world_se3_object;
        let edges = visible_model_edge_samples(model, &cam, &camera_se3_object, 6.0, 400);
        let inside = edges.iter().filter(|s| {
            let x =
                camera_se3_object.transform_vector(&s.x_obj) + camera_se3_object.translation.vector;
            cam.project(&x).is_some_and(|u| cam.inside(u, 2.0))
        });
        (moved, inside.count() as f64 / edges.len().max(1) as f64)
    };
    let (mut near, mut far) = (0.0, 0.5);
    for _ in 0..16 {
        let middle = 0.5 * (near + far);
        if at(middle).1 > share {
            near = middle;
        } else {
            far = middle;
        }
    }
    Ok(at(near))
}

/// Markdown summary of a [`ColdStartReport`].
#[must_use]
pub fn format_cold_start_markdown(r: &ColdStartReport) -> String {
    let c = &r.config;
    let n = r.trials.len();
    let mut out = format!(
        "Cold start: `{}` ({}) | tier B | N={} (seeds {}..{}), placement ±{} mm, any yaw{}\n\n",
        c.scenario.slug(),
        r.asset.title(),
        n,
        c.base_seed,
        c.base_seed + n as u64 - 1,
        c.placement_half_mm,
        c.in_view.map_or_else(String::new, |[a, b]| format!(
            ", {a} to {b} of the visible edges in the image"
        )) + if c.second_part.is_some() {
            ", a second part beside it"
        } else {
            ""
        }
    );
    out.push_str("| Right | Ambiguous | Confidently wrong | Right rate 95 % CI | Wrong rate one-sided 95 % bound |\n");
    out.push_str("|---:|---:|---:|---|---:|\n");
    out.push_str(&format!(
        "| {}/{n} | {}/{n} | {}/{n} | [{:.1}, {:.1}] % | ≤ {:.1} % |\n",
        r.right,
        r.ambiguous,
        r.wrong,
        r.right_ci95_pct[0],
        r.right_ci95_pct[1],
        r.wrong_upper_95_pct
    ));
    for t in r
        .trials
        .iter()
        .filter(|t| t.outcome == ColdStartOutcome::Wrong)
    {
        if let Some([mm, deg]) = t.error_mm_deg {
            out.push_str(&format!(
                "\nwrong: trial {} (seed {}) placement [{:.1} mm, {:.1} mm, {:.1}°] error {mm:.2} mm / {deg:.2}°",
                t.trial, t.seed, t.placement_mm_deg[0], t.placement_mm_deg[1], t.placement_mm_deg[2]
            ));
        }
    }
    out
}
