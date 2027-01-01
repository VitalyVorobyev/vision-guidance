//! Does the reported covariance of a part's pose match the error? The statistical checks N1 to
//! N6 and N9 of `docs/dev/adr/0021-constant-calibration-error.md`.
//!
//! Every run hides errors of the hand-eye and the joints (or of the static camera) that are
//! drawn from the covariance its cell declares. The normalised error (NEES) is scored on the
//! covariance the follower reports: the filter's plus, where it reports one, that of the
//! constant errors. A follower that reports only the filter's covariance is scored on that
//! alone; the checks that change the declared sigma then have no value.
//!
//! Scored is the estimate at the first control step after a camera frame has arrived, once per
//! frame, also when the filter rejects the frame.
//!
//! A large declared covariance also covers an error that nobody declared. N9 therefore takes the
//! drawn error out of the measured one and scores what is left on the filter's covariance alone.
//!
//! The limits, seeds and run counts are those of the ADR and are not options.

use std::sync::Mutex;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::Instant;

use anyhow::{Context, Result, bail, ensure};
use nalgebra::{DMatrix, DVector, Isometry3, Matrix3, Matrix6, UnitQuaternion, Vector3, Vector6};
use serde::{Deserialize, Serialize};
use vg_core::{
    CalibrationCovariance, DeterministicRng, RobotError, RobotUncertainty, WorkpieceLibrary,
    perturb_right,
};
use vg_eval::{ScenarioConfig, ScenarioId, ScoredEstimate, object_follow_model, run_object_follow};
use vg_sim::CalibrationMismatch;

use crate::scene_draw::{
    RobotErrorLevel, apply_pipeline_latency, apply_servo_lag, place_beside_station,
};
use crate::static_camera_study::{StaticStudyConfig, run_static_camera_study};

/// Order of the pose parameters.
const POSE_AXES: [&str; 6] = ["rx", "ry", "rz", "tx", "ty", "tz"];
/// Accepted 95 % interval of the mean position NEES (ideal 3).
const POSITION_NEES: [f64; 2] = [1.2, 5.0];
/// Upper limit of the 95 % interval of the mean 6-value NEES (ideal 6).
const POSE_NEES_MAX: f64 = 7.0;
/// Runs per cell.
const RUNS: usize = 60;
/// Runs of the cell of N5, whose 6-value score is expected closest to its limit.
const N5_RUNS: usize = 120;
/// Runs per cell of the pilot.
const PILOT_RUNS: usize = 3;
/// Stride between the seeds of a cell. The static camera uses consecutive seeds.
const SEED_STRIDE: u64 = 7919;
/// Smallest share of a run's camera frames that must be scored. A run that ends early has seen
/// only a part of the errors.
const MIN_SCORED_SHARE: f64 = 0.9;
/// Smallest window of a run, as a share of the window of a run that locks on its first image.
/// The window starts after the lock, so a late lock shortens it.
const MIN_WINDOW_SHARE: f64 = 0.8;
/// Resamples of the bootstrap.
const RESAMPLES: usize = 10_000;
/// Stream salt of the drawn errors.
const ERROR_SALT: u64 = 0x5CE2_0003;
/// Joint noise of the cells with latency and lag (rad).
const JOINT_NOISE_RAD: f64 = 1.5e-4;

/// The seeds of a pass over all cells.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SeedSet {
    /// Three runs per cell, to find faults and measure the time. Decides nothing.
    Pilot,
    /// The follower that reports only the covariance of its filter.
    Baseline,
    /// The follower that also reports the covariance of the constant errors.
    Gate,
    /// The gate after a failure and its fix.
    GateAfterFix,
    /// The gate after a second failure and its fix.
    GateAfterSecondFix,
}

impl SeedSet {
    /// Every set.
    pub const ALL: [Self; 5] = [
        Self::Pilot,
        Self::Baseline,
        Self::Gate,
        Self::GateAfterFix,
        Self::GateAfterSecondFix,
    ];

    /// Name on the command line.
    #[must_use]
    pub const fn slug(self) -> &'static str {
        match self {
            Self::Pilot => "pilot",
            Self::Baseline => "baseline",
            Self::Gate => "gate",
            Self::GateAfterFix => "gate-after-fix",
            Self::GateAfterSecondFix => "gate-after-second-fix",
        }
    }

    const fn base(self) -> u64 {
        match self {
            Self::Pilot => 61_000,
            Self::Baseline => 63_000,
            Self::Gate => 65_000,
            Self::GateAfterFix => 66_000,
            Self::GateAfterSecondFix => 67_000,
        }
    }

    const fn runs(self, gate: Gate) -> usize {
        match (self, gate) {
            (Self::Pilot, _) => PILOT_RUNS,
            (_, Gate::N5) => N5_RUNS,
            _ => RUNS,
        }
    }

    fn seed(self, scene: Scene, run: usize) -> u64 {
        let stride = match scene {
            Scene::StaticCamera => 1,
            Scene::Dome | Scene::Housing => SEED_STRIDE,
        };
        self.base() + run as u64 * stride
    }

    /// Seeds are used once, so those of the gate must not be spent on a follower that cannot
    /// pass it, nor those of the baseline on a later follower. `without_score` names the checks
    /// that a pilot run gives no value.
    fn check_follower(self, reports_constant_errors: bool, without_score: &[String]) -> Result<()> {
        match (self, reports_constant_errors) {
            (Self::Pilot, _) | (Self::Baseline, false) => Ok(()),
            (Self::Baseline, true) => {
                bail!("the baseline is for the follower that reports only its filter's covariance")
            }
            (_, true) if without_score.is_empty() => Ok(()),
            (_, true) => bail!(
                "no score exists for {}: the seeds of `{}` would be spent for nothing",
                without_score.join(", "),
                self.slug()
            ),
            (_, false) => bail!(
                "the follower does not report the covariance of the constant errors: \
                 the seeds of `{}` would be spent for nothing",
                self.slug()
            ),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Scene {
    /// Moving dome, camera at 0.32 m.
    Dome,
    /// Moving housing, camera at 0.45 m.
    Housing,
    /// Static camera that the robot partly hides.
    StaticCamera,
}

impl Scene {
    const fn scenario(self) -> ScenarioId {
        match self {
            Self::Dome => ScenarioId::G7DomeConveyorWobble,
            Self::Housing => ScenarioId::G7HousingTurntable,
            Self::StaticCamera => ScenarioId::G8StaticGuideOccluded,
        }
    }
}

/// What a cell declares about its constant errors.
#[derive(Clone, Copy, Debug)]
enum Errors {
    /// Independent hand-eye and joint errors of a real arm's size.
    Arm(RobotErrorLevel),
    /// Hand-eye: 5 mrad about the camera and 0.5 mm, exact robot.
    HandEyeTurn,
    /// Hand-eye: 5 mrad about the part and 0.6 mm, so that rotation and translation are
    /// correlated. Exact robot.
    HandEyeTurnAboutPart,
    /// The sigmas of the static camera's scenario.
    StaticCamera,
}

struct Cell {
    name: &'static str,
    /// The check the cell belongs to.
    gate: Gate,
    scene: Scene,
    errors: Errors,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Gate {
    /// Ideal timing; also scored with half and double sigma (N3). It, N4 and N5 are also scored
    /// without the drawn error (N9).
    N1,
    /// Latency, servo lag and joint noise.
    N2,
    N4,
    N5,
    N6,
}

const fn cell(name: &'static str, gate: Gate, scene: Scene, errors: Errors) -> Cell {
    Cell {
        name,
        gate,
        scene,
        errors,
    }
}

const KUKA: Errors = Errors::Arm(RobotErrorLevel::KUKA);
const DS8: Errors = Errors::Arm(RobotErrorLevel::DS8);

const CELLS: [Cell; 11] = [
    cell("KUKA, dome", Gate::N1, Scene::Dome, KUKA),
    cell("KUKA, housing", Gate::N1, Scene::Housing, KUKA),
    cell("DS8, dome", Gate::N1, Scene::Dome, DS8),
    cell("DS8, housing", Gate::N1, Scene::Housing, DS8),
    cell("KUKA, dome, latency", Gate::N2, Scene::Dome, KUKA),
    cell("KUKA, housing, latency", Gate::N2, Scene::Housing, KUKA),
    cell("DS8, dome, latency", Gate::N2, Scene::Dome, DS8),
    cell("DS8, housing, latency", Gate::N2, Scene::Housing, DS8),
    cell(
        "hand-eye 5 mrad",
        Gate::N4,
        Scene::Housing,
        Errors::HandEyeTurn,
    ),
    cell(
        "hand-eye 5 mrad about the part",
        Gate::N5,
        Scene::Housing,
        Errors::HandEyeTurnAboutPart,
    ),
    cell(
        "static camera",
        Gate::N6,
        Scene::StaticCamera,
        Errors::StaticCamera,
    ),
];

/// Which error of a run is scored, on which covariance. The run itself does not depend on it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Score {
    /// The whole error, on everything the follower reports.
    Declared,
    /// The same with half the sigma of the constant errors.
    Half,
    /// The same with double their sigma.
    Double,
    /// The same with their correlations dropped.
    Uncorrelated,
    /// The error without the part that the camera's wrong pose causes, on the filter's
    /// covariance alone.
    Rest,
}

impl Score {
    fn text(self, accepted: Accepted) -> String {
        let quantity = if accepted == Accepted::PoseUpper {
            "position and rotation"
        } else {
            "position"
        };
        let of = match self {
            Self::Declared => return quantity.to_owned(),
            Self::Half => "half sigma",
            Self::Double => "double sigma",
            Self::Uncorrelated => "correlations dropped",
            Self::Rest => "without the drawn error",
        };
        format!("{quantity}, {of}")
    }

    /// The error and its covariance; `None` where the run does not report what is needed.
    fn of(self, e: &ScoredEstimate) -> Option<(Vector6<f64>, Matrix6<f64>)> {
        if self == Self::Rest {
            return Some((e.error - e.camera_error?, e.filter_covariance));
        }
        let Some(constant) = e.constant_covariance else {
            return (self == Self::Declared).then_some((e.error, e.filter_covariance));
        };
        let scale = match self {
            Self::Declared => 1.0,
            Self::Half => 0.25,
            Self::Double => 4.0,
            Self::Uncorrelated | Self::Rest => return None,
        };
        Some((e.error, e.filter_covariance + constant * scale))
    }
}

/// Mean normalised squared error of a run.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct MeanNees {
    /// Position alone, ideally 3.
    pub position: f64,
    /// Position and rotation, ideally 6. Not measured for the static camera.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pose: Option<f64>,
}

fn mean_nees(estimates: &[ScoredEstimate], score: Score) -> Option<MeanNees> {
    let mut sum = [0.0; 2];
    for e in estimates {
        let (error, c) = score.of(e)?;
        let position: Matrix3<f64> = c.fixed_view::<3, 3>(0, 0).into_owned();
        let p: Vector3<f64> = error.fixed_rows::<3>(0).into_owned();
        sum[0] += p.dot(&(position.try_inverse()? * p));
        sum[1] += error.dot(&(c.try_inverse()? * error));
    }
    let n = estimates.len() as f64;
    let mean = sum.map(|s| s / n);
    mean.iter().all(|m| m.is_finite()).then_some(MeanNees {
        position: mean[0],
        pose: Some(mean[1]),
    })
}

/// One run.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct NeesRun {
    /// Seed.
    pub seed: u64,
    /// Scored camera frames. The static camera is scored at the last frame that shows the part.
    pub frames: usize,
    /// Camera frames in the steady window, up to the planned end of the run.
    pub window_frames: usize,
    /// The controller stopped.
    pub stopped: bool,
    /// On the reported covariance; `None` when the run has no frame to score.
    pub nees: Option<MeanNees>,
    /// With half the declared sigma of the constant errors.
    pub nees_half_sigma: Option<MeanNees>,
    /// With double the declared sigma of the constant errors.
    pub nees_double_sigma: Option<MeanNees>,
    /// Without the drawn error, on the filter's covariance alone. `None` for the static camera.
    pub nees_rest: Option<MeanNees>,
    /// Gates of the scenario that failed. With the drawn errors they are expected to. They are only
    /// reported, also a joint that the simulator held at its position limit: the check compares
    /// the reported covariance with the error of the estimate, whatever motion led there.
    pub scenario_failures: Vec<String>,
    /// Wall time (s). Not reproducible: left out of the JSON.
    #[serde(skip)]
    pub wall_s: f64,
}

impl NeesRun {
    /// Share of the camera frames in the window that were scored.
    fn scored_share(&self) -> f64 {
        self.frames as f64 / self.window_frames.max(1) as f64
    }

    /// The run locked early enough, went to its end and scored enough of its frames.
    /// `planned_frames` is the window of a run that locks on its first image.
    fn is_complete(&self, planned_frames: usize) -> bool {
        !self.stopped
            && self.window_frames as f64 >= MIN_WINDOW_SHARE * planned_frames as f64
            && self.scored_share() >= MIN_SCORED_SHARE
    }

    fn scored(&self, score: Score) -> Option<MeanNees> {
        match score {
            Score::Declared => self.nees,
            Score::Half => self.nees_half_sigma,
            Score::Double => self.nees_double_sigma,
            Score::Uncorrelated => None,
            Score::Rest => self.nees_rest,
        }
    }
}

/// The runs of a cell.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct NeesCell {
    /// Errors, part and timing.
    pub name: String,
    /// In seed order.
    pub runs: Vec<NeesRun>,
}

/// Outcome of a check.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum NeesVerdict {
    /// As the ADR requires.
    Pass,
    /// Not as the ADR requires.
    Fail,
    /// A run is missing: it has no value, stopped, locked too late or scored too few of its
    /// frames. The check does not fail even if every missing run has a NEES of 0, so nothing is
    /// decided.
    Undecided,
}

/// One check on one cell.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct NeesCheck {
    /// Number in the ADR.
    pub gate: String,
    /// Cell.
    pub cell: String,
    /// What was scored, and with which sigmas.
    pub score: String,
    /// What the ADR accepts.
    pub accepted: String,
    /// Mean that a linear model of the filter expects for the follower that was run.
    pub expected: String,
    /// Mean over the runs.
    pub mean: Option<f64>,
    /// 95 % bootstrap interval over the seeds.
    pub ci95: Option<[f64; 2]>,
    /// The same with a NEES of 0 for every missing run, so the real interval is not lower.
    /// `None` when no run is missing or none has a value.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ci95_missing_as_zero: Option<[f64; 2]>,
    /// Verdict.
    pub verdict: NeesVerdict,
}

/// Report of [`run_nees_gate`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct NeesGateReport {
    /// Seeds.
    pub seeds: SeedSet,
    /// The wrist-camera follower reports the covariance of the constant errors. Without it, it
    /// is scored on the covariance of its filter.
    pub reports_constant_errors: bool,
    /// The checks.
    pub checks: Vec<NeesCheck>,
    /// Every run.
    pub cells: Vec<NeesCell>,
}

impl NeesGateReport {
    /// Verdict of the gate: one failed check fails it, and otherwise one undecided check leaves
    /// it undecided. `None` for the pilot and the baseline, which are not a gate.
    #[must_use]
    pub fn verdict(&self) -> Option<NeesVerdict> {
        if matches!(self.seeds, SeedSet::Pilot | SeedSet::Baseline) {
            return None;
        }
        let any = |v| self.checks.iter().any(|c| c.verdict == v);
        Some(if any(NeesVerdict::Fail) {
            NeesVerdict::Fail
        } else if any(NeesVerdict::Undecided) {
            NeesVerdict::Undecided
        } else {
            NeesVerdict::Pass
        })
    }
}

/// Constant errors as a cell declares them.
struct Declared {
    hand_eye: CalibrationCovariance,
    robot: RobotUncertainty,
}

/// A hand-eye covariance from `[r; t]` columns: `columns · diag(sigma²) · columnsᵀ`.
fn hand_eye_covariance(
    columns: &Matrix6<f64>,
    rotation_rad: f64,
    translation_m: f64,
) -> Result<CalibrationCovariance> {
    let (r, t) = (rotation_rad, translation_m);
    let scaled = columns * Matrix6::from_diagonal(&Vector6::new(r, r, r, t, t, t));
    let c = scaled * scaled.transpose();
    Ok(CalibrationCovariance::new(
        POSE_AXES.map(|a| format!("wrist_camera.pose.{a}")).to_vec(),
        (0..6)
            .map(|i| (0..6).map(|j| c[(i, j)]).collect())
            .collect(),
        Vec::new(),
        None,
    )?)
}

impl Declared {
    fn new(cell: &Cell, cfg: &ScenarioConfig) -> Result<Self> {
        let independent = Matrix6::identity();
        let (hand_eye, joint_rad) = match cell.errors {
            Errors::Arm(level) => (
                hand_eye_covariance(
                    &independent,
                    level.hand_eye_mrad * 1e-3,
                    level.hand_eye_mm * 1e-3,
                )?,
                level.joint_mrad * 1e-3,
            ),
            Errors::HandEyeTurn => (hand_eye_covariance(&independent, 5e-3, 0.5e-3)?, 0.0),
            Errors::HandEyeTurnAboutPart => {
                // A turn r about the point p moves the camera by p × r.
                let mut columns = independent;
                columns
                    .fixed_view_mut::<3, 3>(3, 0)
                    .copy_from(&part_in_camera(cfg)?.cross_matrix());
                (hand_eye_covariance(&columns, 5e-3, 0.6e-3)?, 0.0)
            }
            Errors::StaticCamera => bail!("the static camera draws its error in its own study"),
        };
        let joint_noise = if cell.gate == Gate::N2 {
            JOINT_NOISE_RAD
        } else {
            0.0
        };
        Ok(Self {
            hand_eye,
            robot: RobotUncertainty::new(
                Some(RobotError::Joints {
                    sigma_rad: vec![joint_rad; 6],
                }),
                Some(joint_noise),
            )?,
        })
    }

    /// Hide one draw of the errors in `cfg`. Cells with the same seed share the random numbers.
    fn draw(&self, cfg: &mut ScenarioConfig) -> Result<()> {
        let mut rng = DeterministicRng::new(cfg.seed).fork(ERROR_SALT);
        let Some(RobotError::Joints { sigma_rad }) = self.robot.systematic() else {
            bail!("the study declares joint errors");
        };
        cfg.actuator.joint_bias_rad = sigma_rad.iter().map(|s| s * rng.normal(0.0, 1.0)).collect();
        cfg.actuator.repeatability_std_rad = self.robot.joint_noise_sigma_rad().unwrap_or(0.0);
        cfg.calibration_mismatch = hand_eye_error(&draw_from(&self.hand_eye, &mut rng)?);
        Ok(())
    }
}

/// Origin of the part in the camera at the goal pose (m).
fn part_in_camera(cfg: &ScenarioConfig) -> Result<Vector3<f64>> {
    let spec = cfg
        .object_follow()
        .context("the scenario follows no part")?;
    let model = object_follow_model(cfg, &WorkpieceLibrary::builtin_only())?;
    Ok(spec
        .goal
        .object_se3_cam(&model)
        .inverse()
        .translation
        .vector)
}

/// One draw from a covariance, in the order of its labels.
fn draw_from(c: &CalibrationCovariance, rng: &mut DeterministicRng) -> Result<Vector6<f64>> {
    let labels = POSE_AXES.map(|a| format!("wrist_camera.pose.{a}"));
    ensure!(
        c.labels() == labels,
        "the study draws hand-eye errors only, not {:?}",
        c.labels()
    );
    let m = c.matrix();
    let root = DMatrix::from_fn(6, 6, |i, j| m[i][j])
        .cholesky()
        .context("the hand-eye covariance is singular")?;
    let unit = DVector::from_fn(6, |_, _| rng.normal(0.0, 1.0));
    Ok(Vector6::from_iterator((root.l() * unit).iter().copied()))
}

/// The simulator's fields for the hand-eye error `true = assumed · Exp(rt)`.
fn hand_eye_error(rt: &Vector6<f64>) -> CalibrationMismatch {
    let error = perturb_right(&Isometry3::identity(), rt);
    // The fields turn about the camera's Z axis first and then about an axis in its XY plane.
    let q = error.rotation;
    let yaw = 2.0 * q.k.atan2(q.w);
    let tilt = (UnitQuaternion::from_axis_angle(&Vector3::z_axis(), -yaw) * q).scaled_axis();
    let t_mm = error.translation.vector * 1e3;
    CalibrationMismatch {
        eih_dx_mm: t_mm.x,
        eih_dy_mm: t_mm.y,
        eih_dz_mm: t_mm.z,
        eih_dyaw_deg: yaw.to_degrees(),
        eih_dtilt_deg: [tilt.x.to_degrees(), tilt.y.to_degrees()],
        ..CalibrationMismatch::default()
    }
}

/// The configuration of a wrist-camera run: a new place of the part and hidden errors.
fn run_config(cell: &Cell, seed: u64) -> Result<ScenarioConfig> {
    let mut cfg = ScenarioConfig {
        seed,
        ..ScenarioConfig::preset(cell.scene.scenario())
    };
    place_beside_station(&mut cfg);
    if cell.gate == Gate::N2 {
        apply_pipeline_latency(&mut cfg);
        apply_servo_lag(&mut cfg);
    }
    Declared::new(cell, &cfg)?.draw(&mut cfg)?;
    Ok(cfg)
}

/// Camera frames in the steady window of a run that locks on its first image. The static camera
/// is scored once.
fn planned_frames(cell: &Cell) -> usize {
    let cfg = ScenarioConfig::preset(cell.scene.scenario());
    match cfg.object_follow() {
        Some(of) if of.static_camera.is_none() => {
            ((cfg.duration_s - of.steady_after_lock_s) * cfg.timing.camera_fps).round() as usize
        }
        _ => 1,
    }
}

/// A run, and whether the follower reports the covariance of the constant errors (`None`: no
/// frame to tell, or the static camera).
fn run_one(cell: &Cell, seed: u64, render_threads: usize) -> Result<(NeesRun, Option<bool>)> {
    let start = Instant::now();
    if cell.scene == Scene::StaticCamera {
        let report = run_static_camera_study(&StaticStudyConfig {
            trials: 1,
            base_seed: seed,
            ..StaticStudyConfig::new(cell.scene.scenario())
        })?;
        let t = &report.trials[0];
        let nees = t.nees_pos.map(|position| MeanNees {
            position,
            pose: None,
        });
        let run = NeesRun {
            seed,
            frames: usize::from(nees.is_some()),
            window_frames: 1,
            stopped: t.stopped,
            nees,
            nees_half_sigma: None,
            nees_double_sigma: None,
            nees_rest: None,
            scenario_failures: t.failure_reasons.clone(),
            wall_s: start.elapsed().as_secs_f64(),
        };
        return Ok((run, None));
    }
    let mut cfg = run_config(cell, seed)?;
    if let Some(of) = cfg.object_follow_mut() {
        of.render_threads = render_threads;
    }
    run_of(&cfg, start)
}

/// [`run_one`] for the configuration of a wrist-camera run.
fn run_of(cfg: &ScenarioConfig, start: Instant) -> Result<(NeesRun, Option<bool>)> {
    let out = run_object_follow(cfg)?;
    let run = NeesRun {
        seed: cfg.seed,
        frames: out.estimates.len(),
        window_frames: out.window_frames,
        stopped: out.report.stopped,
        nees: mean_nees(&out.estimates, Score::Declared),
        nees_half_sigma: mean_nees(&out.estimates, Score::Half),
        nees_double_sigma: mean_nees(&out.estimates, Score::Double),
        nees_rest: mean_nees(&out.estimates, Score::Rest),
        scenario_failures: out.report.failure_reasons,
        wall_s: start.elapsed().as_secs_f64(),
    };
    let reports = out
        .estimates
        .first()
        .map(|e| e.constant_covariance.is_some());
    Ok((run, reports))
}

/// Run every cell on `seeds`, with `threads` runs at a time.
///
/// # Errors
/// `seeds` do not belong to the follower that is built, or a run fails.
pub fn run_nees_gate(seeds: SeedSet, threads: usize) -> Result<NeesGateReport> {
    if seeds != SeedSet::Pilot {
        let probe = |cell: &Cell| run_one(cell, SeedSet::Pilot.seed(cell.scene, 0), 0);
        let reports = probe(&CELLS[0])?.1;
        let reports = reports.context("the pilot run has no frame to score")?;
        let mut without_score = Vec::new();
        if reports {
            for gate in [Gate::N1, Gate::N2, Gate::N4, Gate::N5, Gate::N6] {
                let cell = CELLS.iter().find(|c| c.gate == gate);
                let cell = cell.context("every check has a cell")?;
                without_score.extend(checks_without_score(cell, &probe(cell)?.0));
            }
        }
        seeds.check_follower(reports, &without_score)?;
    }
    let jobs: Vec<(usize, u64)> = CELLS
        .iter()
        .enumerate()
        .flat_map(|(i, c)| (0..seeds.runs(c.gate)).map(move |k| (i, seeds.seed(c.scene, k))))
        .collect();
    let render_threads = usize::from(threads > 1);
    let next = AtomicUsize::new(0);
    let done = Mutex::new(Vec::with_capacity(jobs.len()));
    std::thread::scope(|scope| {
        for _ in 0..threads.clamp(1, jobs.len()) {
            scope.spawn(|| {
                while let Some(&(cell, seed)) = jobs.get(next.fetch_add(1, Ordering::Relaxed)) {
                    let run = run_one(&CELLS[cell], seed, render_threads);
                    done.lock().expect("no run panicked").push((cell, run));
                }
            });
        }
    });
    let mut cells: Vec<NeesCell> = CELLS
        .iter()
        .map(|c| NeesCell {
            name: c.name.to_owned(),
            runs: Vec::with_capacity(seeds.runs(c.gate)),
        })
        .collect();
    let mut reports_constant_errors = false;
    for (cell, run) in done.into_inner().expect("no run panicked") {
        let (run, reports) = run?;
        reports_constant_errors |= reports == Some(true);
        cells[cell].runs.push(run);
    }
    for c in &mut cells {
        c.runs.sort_by_key(|r| r.seed);
    }
    Ok(NeesGateReport {
        seeds,
        reports_constant_errors,
        checks: checks(&cells, reports_constant_errors),
        cells,
    })
}

/// What the ADR accepts.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Accepted {
    /// Position NEES within [`POSITION_NEES`].
    Position,
    /// Position NEES not above it.
    PositionUpper,
    /// Position NEES not within it.
    PositionOutside,
    /// 6-value NEES not above [`POSE_NEES_MAX`].
    PoseUpper,
}

impl Accepted {
    fn admits(self, [lo, hi]: [f64; 2]) -> bool {
        let within = lo >= POSITION_NEES[0] && hi <= POSITION_NEES[1];
        match self {
            Self::Position => within,
            Self::PositionUpper => hi <= POSITION_NEES[1],
            Self::PositionOutside => !within,
            Self::PoseUpper => hi <= POSE_NEES_MAX,
        }
    }

    /// The upper limit, for the checks that have one. More NEES never helps such a check.
    const fn upper_limit(self) -> Option<f64> {
        match self {
            Self::Position | Self::PositionUpper => Some(POSITION_NEES[1]),
            Self::PoseUpper => Some(POSE_NEES_MAX),
            Self::PositionOutside => None,
        }
    }

    const fn value(self, n: &MeanNees) -> Option<f64> {
        match self {
            Self::PoseUpper => n.pose,
            _ => Some(n.position),
        }
    }

    fn text(self) -> String {
        let [lo, hi] = POSITION_NEES;
        match self {
            Self::Position => format!("inside [{lo}, {hi}]"),
            Self::PositionUpper => format!("upper end ≤ {hi}"),
            Self::PositionOutside => format!("must not be inside [{lo}, {hi}]"),
            Self::PoseUpper => format!("upper end ≤ {POSE_NEES_MAX}"),
        }
    }
}

/// A check on a cell, with the mean a linear model of the filter expects: for a follower that
/// reports only the filter's covariance, and for one that also reports that of the constant
/// errors.
struct Check(&'static str, Score, Accepted, [&'static str; 2]);

fn checks_of(cell: &Cell) -> Vec<Check> {
    use Accepted::{PoseUpper, Position, PositionOutside, PositionUpper};
    use Score::{Declared, Double, Half, Rest, Uncorrelated};
    let kuka = cell.name.starts_with("KUKA");
    let dome = cell.scene == Scene::Dome;
    let mut checks = match cell.gate {
        Gate::N1 => {
            let expected = match (kuka, dome) {
                (true, true) => ["7.0", "2.8"],
                (true, false) => ["6.5", "2.8"],
                (false, true) => ["74", "3.0"],
                (false, false) => ["67", "3.0"],
            };
            vec![
                Check("N1", Declared, Position, expected),
                Check("N3", Half, PositionOutside, ["–", "8.6 to 12"]),
                Check("N3", Double, PositionOutside, ["–", "0.75"]),
            ]
        }
        Gate::N2 => {
            let expected = match (kuka, dome) {
                (true, true) => ["2.4", "2.0"],
                (true, false) => ["2.3", "2.1"],
                (false, true) => ["25", "2.9"],
                (false, false) => ["23", "2.9"],
            };
            vec![Check("N2", Declared, Position, expected)]
        }
        Gate::N4 => vec![
            Check("N4", Declared, Position, ["26", "2.9"]),
            Check("N4", Declared, PoseUpper, ["46", "4.4"]),
        ],
        Gate::N5 => vec![
            Check("N5", Declared, Position, ["4.8", "2.7"]),
            Check("N5", Declared, PoseUpper, ["13", "5.4"]),
            Check("N5", Uncorrelated, PositionOutside, ["–", "1.0"]),
        ],
        Gate::N6 => vec![Check("N6", Declared, Position, ["3.2", "3.2"])],
    };
    if matches!(cell.gate, Gate::N1 | Gate::N4 | Gate::N5) {
        let [position, pose] = if dome {
            [["0.17", "0.40"], ["0.82", "2.4"]]
        } else {
            [["0.22", "0.47"], ["0.33", "0.80"]]
        };
        checks.push(Check("N9", Rest, PositionUpper, position));
        checks.push(Check("N9", Rest, PoseUpper, pose));
    }
    checks
}

/// Checks of `cell` for which `run` has no value.
fn checks_without_score(cell: &Cell, run: &NeesRun) -> Vec<String> {
    checks_of(cell)
        .into_iter()
        .filter(|Check(_, score, accepted, _)| {
            run.scored(*score)
                .and_then(|n| accepted.value(&n))
                .is_none()
        })
        .map(|Check(gate, score, accepted, _)| format!("{gate} ({})", score.text(accepted)))
        .collect()
}

fn checks(cells: &[NeesCell], reports_constant_errors: bool) -> Vec<NeesCheck> {
    let mut out = Vec::new();
    for (cell, measured) in CELLS.iter().zip(cells) {
        let planned = planned_frames(cell);
        for Check(gate, score, accepted, expected) in checks_of(cell) {
            let value = |r: &NeesRun| r.scored(score).and_then(|n| accepted.value(&n));
            let values: Option<Vec<f64>> = measured.runs.iter().map(value).collect();
            let ci95 = values.as_deref().and_then(bootstrap_ci95);
            let present: Vec<Option<f64>> = measured
                .runs
                .iter()
                .map(|r| value(r).filter(|_| r.is_complete(planned)))
                .collect();
            let complete = present.iter().all(Option::is_some);
            // A NEES is never negative, so a check that is above its limit even with 0 for every
            // missing run fails whatever these runs would have given.
            let ci95_missing_as_zero = if complete || present.iter().all(Option::is_none) {
                None
            } else {
                let least: Vec<f64> = present.iter().map(|v| v.unwrap_or(0.0)).collect();
                bootstrap_ci95(&least)
            };
            let fails_anyway = ci95_missing_as_zero
                .zip(accepted.upper_limit())
                .is_some_and(|([_, hi], limit)| hi > limit);
            out.push(NeesCheck {
                gate: gate.to_owned(),
                cell: cell.name.to_owned(),
                score: score.text(accepted),
                accepted: accepted.text(),
                expected: expected[usize::from(reports_constant_errors)].to_owned(),
                mean: ci95
                    .and(values.as_deref())
                    .map(|v| v.iter().sum::<f64>() / v.len() as f64),
                ci95,
                ci95_missing_as_zero,
                verdict: match ci95 {
                    Some(ci) if complete && accepted.admits(ci) => NeesVerdict::Pass,
                    Some(_) if complete => NeesVerdict::Fail,
                    _ if fails_anyway => NeesVerdict::Fail,
                    _ => NeesVerdict::Undecided,
                },
            });
        }
    }
    out
}

/// 95 % interval of the mean: percentiles of the means of [`RESAMPLES`] samples drawn with
/// replacement. `None` for an empty sample.
fn bootstrap_ci95(values: &[f64]) -> Option<[f64; 2]> {
    if values.is_empty() {
        return None;
    }
    let n = values.len();
    let mut rng = DeterministicRng::new(0);
    let mut means: Vec<f64> = (0..RESAMPLES)
        .map(|_| {
            let sum: f64 = (0..n)
                .map(|_| values[((rng.uniform01() * n as f64) as usize).min(n - 1)])
                .sum();
            sum / n as f64
        })
        .collect();
    means.sort_by(f64::total_cmp);
    let at = |q: f64| means[(q * RESAMPLES as f64) as usize];
    Some([at(0.025), at(0.975)])
}

/// The report as Markdown.
#[must_use]
pub fn format_nees_gate_markdown(r: &NeesGateReport) -> String {
    let pilot = r.seeds == SeedSet::Pilot;
    let mut out = format!(
        "NEES gate (ADR 0021): seeds `{}` | tier B\n\n{}\n\n",
        r.seeds.slug(),
        match r.verdict() {
            Some(NeesVerdict::Pass) => "**Gate: passed.**",
            Some(NeesVerdict::Fail) => "**Gate: FAILED.**",
            Some(NeesVerdict::Undecided) =>
                "**Gate: undecided, so not passed. Its seeds are used up.**",
            None if pilot => "Not a verdict: a pilot has too few runs to decide a check.",
            None => "Not a verdict: the baseline records the follower before the change.",
        }
    );
    if !r.reports_constant_errors {
        out.push_str(
            "The wrist-camera follower reports the covariance of its filter only, and N1, N2, \
             N4, N5 and N9 are scored on it. The drawn errors are not in it, so the gate is expected \
             to fail. N9, which leaves them out, is expected to pass, and a check with small errors or latency can still pass. Other sigmas cannot \
             be scored. The static camera (N6) reports its calibration covariance already.\n\n",
        );
    }
    out.push_str(
        "| Check | Cell | Score | Mean | 95 % interval | Accepted | Expected mean | Verdict |\n\
         |---|---|---|---:|---:|---|---:|---|\n",
    );
    for c in &r.checks {
        out.push_str(&format!(
            "| {} | {} | {} | {} | {} | {} | {} | {} |\n",
            c.gate,
            c.cell,
            c.score,
            c.mean.map_or_else(|| "–".to_owned(), |m| format!("{m:.2}")),
            match (c.ci95_missing_as_zero, c.ci95) {
                (Some([a, b]), _) => format!("at least {a:.2} to {b:.2} (missing runs as 0)"),
                (None, Some([a, b])) => format!("{a:.2} to {b:.2}"),
                (None, None) => "–".to_owned(),
            },
            c.accepted,
            c.expected,
            match c.verdict {
                NeesVerdict::Undecided => "undecided",
                _ if pilot => "–",
                NeesVerdict::Pass => "pass",
                NeesVerdict::Fail => "FAIL",
            },
        ));
    }
    out.push_str("\n| Cell | Runs | Without a score | Stopped | Frames scored, mean | Shortest window (planned) | Smallest share scored | Time per run (s) |\n|---|---:|---:|---:|---:|---:|---:|---:|\n");
    for (cell, c) in CELLS.iter().zip(&r.cells) {
        let n = c.runs.len().max(1) as f64;
        out.push_str(&format!(
            "| {} | {} | {} | {} | {:.0} | {} ({}) | {:.1} % | {:.1} |\n",
            c.name,
            c.runs.len(),
            c.runs.iter().filter(|r| r.nees.is_none()).count(),
            c.runs.iter().filter(|r| r.stopped).count(),
            c.runs.iter().map(|r| r.frames as f64).sum::<f64>() / n,
            c.runs.iter().map(|r| r.window_frames).min().unwrap_or(0),
            planned_frames(cell),
            100.0 * c.runs.iter().map(NeesRun::scored_share).fold(1.0, f64::min),
            c.runs.iter().map(|r| r.wall_s).sum::<f64>() / n,
        ));
    }
    out
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeSet;

    use vg_eval::scenario_workcell;
    use vg_sim::BurstDropModel;

    use super::*;
    use crate::studies::{StudyConfig, StudyKind};

    fn cell_of(gate: Gate) -> &'static Cell {
        CELLS.iter().find(|c| c.gate == gate).expect("a cell")
    }

    fn matrix(c: &CalibrationCovariance) -> Matrix6<f64> {
        Matrix6::from_fn(|i, j| c.matrix()[i][j])
    }

    /// 20 zeros and 20 ones: the mean of a resample is a binomial count over 40, whose 2.5 %
    /// and 97.5 % quantiles are 14 and 26.
    #[test]
    fn the_bootstrap_gives_the_known_interval_of_a_binomial() {
        let values: Vec<f64> = (0..40).map(|i| f64::from(i % 2)).collect();
        let [lo, hi] = bootstrap_ci95(&values).unwrap();
        assert!((lo * 40.0 - 14.0).abs() < 1e-9, "{lo}");
        assert!((hi * 40.0 - 26.0).abs() < 1e-9, "{hi}");
        assert_eq!(bootstrap_ci95(&values), Some([lo, hi]));
        assert_eq!(bootstrap_ci95(&[2.0; 5]), Some([2.0, 2.0]));
        assert_eq!(bootstrap_ci95(&[]), None);
    }

    /// The interval of a mean of skewed values (χ² with 3 degrees of freedom, the ideal
    /// position NEES) covers the true mean in close to 95 % of the studies.
    #[test]
    fn the_bootstrap_covers_the_mean_of_nees_values() {
        let mut rng = DeterministicRng::new(1);
        let studies = 200;
        let covered = (0..studies)
            .filter(|_| {
                let values: Vec<f64> = (0..RUNS)
                    .map(|_| (0..3).map(|_| rng.normal(0.0, 1.0).powi(2)).sum())
                    .collect();
                let [lo, hi] = bootstrap_ci95(&values).unwrap();
                lo <= 3.0 && hi >= 3.0
            })
            .count();
        assert!((178..=198).contains(&covered), "{covered} of {studies}");
    }

    /// Second moment of 20,000 draws against the declared matrix, for every wrist-camera cell.
    #[test]
    fn the_draws_have_the_declared_covariance_with_its_correlations() {
        for cell in CELLS.iter().filter(|c| c.scene != Scene::StaticCamera) {
            let cfg = ScenarioConfig::preset(cell.scene.scenario());
            let declared = matrix(&Declared::new(cell, &cfg).unwrap().hand_eye);
            let c = Declared::new(cell, &cfg).unwrap().hand_eye;
            let mut rng = DeterministicRng::new(7);
            let n = 20_000;
            let mut sum = Matrix6::zeros();
            for _ in 0..n {
                let x = draw_from(&c, &mut rng).unwrap();
                sum += x * x.transpose();
            }
            let got = sum / f64::from(n);
            for i in 0..6 {
                for j in 0..6 {
                    let scale = (declared[(i, i)] * declared[(j, j)]).sqrt();
                    let off = (got[(i, j)] - declared[(i, j)]) / scale;
                    assert!(off.abs() < 0.04, "{}: [{i},{j}] {off}", cell.name);
                }
            }
        }
    }

    /// A turn about the part leaves the part where the camera sees it, up to the 0.6 mm, while
    /// the camera moves by more than 2 mm. A draw without the correlation would not.
    #[test]
    fn the_correlated_error_turns_the_camera_about_the_part() {
        let cell = cell_of(Gate::N5);
        let cfg = ScenarioConfig::preset(cell.scene.scenario());
        let p = part_in_camera(&cfg).unwrap();
        assert!((0.40..0.50).contains(&p.z), "{p}");
        let c = Declared::new(cell, &cfg).unwrap().hand_eye;
        let m = matrix(&c);
        let correlation = m[(0, 4)] / (m[(0, 0)] * m[(4, 4)]).sqrt();
        assert!(correlation.abs() > 0.9, "{correlation}");
        let mut rng = DeterministicRng::new(3);
        let (mut part2, mut camera2, n) = (0.0, 0.0, 5000);
        for _ in 0..n {
            let x = draw_from(&c, &mut rng).unwrap();
            let delta = perturb_right(&Isometry3::identity(), &x);
            let moved = delta * nalgebra::Point3::from(p) - nalgebra::Point3::from(p);
            part2 += moved.norm_squared() / 3.0;
            camera2 += x.fixed_rows::<3>(3).norm_squared() / 3.0;
        }
        let rms_mm = |s: f64| (s / f64::from(n)).sqrt() * 1e3;
        assert!((rms_mm(part2) - 0.6).abs() < 0.02, "{}", rms_mm(part2));
        assert!(rms_mm(camera2) > 1.8, "{}", rms_mm(camera2));
    }

    /// The run hides exactly the drawn error: the true hand-eye is the assumed one, perturbed
    /// on its right, and the assumed one does not change.
    #[test]
    fn the_run_hides_the_drawn_error_and_nothing_else_from_the_controller() {
        let error = Vector6::new(0.03, -0.05, 0.08, 1e-3, -2e-3, 3e-3);
        let preset = ScenarioConfig::preset(ScenarioId::G7HousingTurntable);
        let cfg = ScenarioConfig {
            calibration_mismatch: hand_eye_error(&error),
            ..preset.clone()
        };
        let cell = scenario_workcell(cfg.own_cell().unwrap(), &cfg).unwrap();
        let assumed = cell.assumed_calibration().inner();
        let want = perturb_right(&assumed.wrist_camera().unwrap().parent_se3_camera, &error);
        let truth = &cell
            .true_calibration()
            .inner()
            .wrist_camera()
            .unwrap()
            .parent_se3_camera;
        let off = want.inverse() * truth;
        assert!(off.translation.vector.norm() < 1e-12, "{off}");
        assert!(off.rotation.angle() < 1e-9, "{off}");
        let told = scenario_workcell(preset.own_cell().unwrap(), &preset).unwrap();
        let json = |c| serde_json::to_string(c).unwrap();
        assert_eq!(json(assumed), json(told.assumed_calibration().inner()));
    }

    #[test]
    fn every_cell_hides_the_errors_it_declares() {
        for cell in CELLS.iter().filter(|c| c.scene != Scene::StaticCamera) {
            let cfg = run_config(cell, 5).unwrap();
            cfg.validate().expect("valid");
            let preset = ScenarioConfig::preset(cell.scene.scenario());
            let spec = cfg.object_follow().unwrap();
            let station = preset.object_follow().unwrap().initial_object_pose;
            assert_ne!(spec.initial_object_pose, station);
            assert_eq!(spec.station, Some(station));
            assert_ne!(cfg.calibration_mismatch.eih_dx_mm, 0.0);
            let arm = matches!(cell.errors, Errors::Arm(_));
            assert_eq!(cfg.actuator.joint_bias_rad.iter().any(|b| *b != 0.0), arm);
            let latency = cell.gate == Gate::N2;
            assert_eq!(cfg.timing.pipeline_latency.is_some(), latency);
            assert_eq!(cfg.actuator.tau_servo_s > 0.0, latency);
            let joint_noise = if latency { JOINT_NOISE_RAD } else { 0.0 };
            assert_eq!(cfg.actuator.repeatability_std_rad, joint_noise);
        }
        let draw = |name| {
            let cell = CELLS.iter().find(|c| c.name == name).unwrap();
            run_config(cell, 5).unwrap().calibration_mismatch.eih_dx_mm
        };
        let ratio = RobotErrorLevel::DS8.hand_eye_mm / RobotErrorLevel::KUKA.hand_eye_mm;
        // Up to the second-order term of the exponential map.
        assert!((draw("DS8, dome") / draw("KUKA, dome") / ratio - 1.0).abs() < 0.01);
        assert_eq!(draw("DS8, dome"), draw("DS8, dome, latency"));
    }

    fn estimate(error_mm: f64, constant: Option<f64>) -> ScoredEstimate {
        let mut error = Vector6::zeros();
        error[0] = error_mm;
        error[3] = 1.0;
        ScoredEstimate {
            error,
            filter_covariance: Matrix6::identity(),
            constant_covariance: constant.map(|c| Matrix6::identity() * c),
            camera_error: Some(Vector6::new(1.0, 0.0, 0.0, 0.0, 0.0, 0.0)),
        }
    }

    /// Filter variance 1, constant variance 4, error 10: 100 / 5, 100 / 2 and 100 / 17. Only
    /// the constant part scales.
    #[test]
    fn half_and_double_sigma_scale_the_constant_part_only() {
        let e = [estimate(10.0, Some(4.0))];
        let position = |s| mean_nees(&e, s).unwrap().position;
        assert!((position(Score::Declared) - 20.0).abs() < 1e-12);
        assert!((position(Score::Half) - 50.0).abs() < 1e-12);
        assert!((position(Score::Double) - 100.0 / 17.0).abs() < 1e-12);
        let pose = mean_nees(&e, Score::Declared).unwrap().pose.unwrap();
        assert!((pose - 20.2).abs() < 1e-12, "{pose}");
    }

    /// Error 10, of which the camera's pose causes 1, filter variance 1. The large constant
    /// covariance does not help.
    #[test]
    fn the_rest_is_scored_on_the_covariance_of_the_filter_alone() {
        let rest = |e| mean_nees(&[e], Score::Rest);
        let n = rest(estimate(10.0, Some(400.0))).unwrap();
        assert!((n.position - 81.0).abs() < 1e-12, "{}", n.position);
        assert!((n.pose.unwrap() - 82.0).abs() < 1e-12);
        assert_eq!(rest(estimate(10.0, None)), Some(n));
        let unknown = ScoredEstimate {
            camera_error: None,
            ..estimate(10.0, Some(400.0))
        };
        assert_eq!(rest(unknown), None);
    }

    /// The position score uses the position block of the covariance, not of its inverse, and
    /// the mean is over the frames.
    #[test]
    fn the_position_score_does_not_depend_on_the_rotation() {
        let mut e = estimate(2.0, None);
        e.filter_covariance[(0, 3)] = 0.9;
        e.filter_covariance[(3, 0)] = 0.9;
        let n = mean_nees(&[e, estimate(0.0, None)], Score::Declared).unwrap();
        assert!((n.position - 2.0).abs() < 1e-12, "{}", n.position);
    }

    #[test]
    fn a_follower_without_the_constant_part_has_one_score() {
        let e = [estimate(3.0, None)];
        assert!((mean_nees(&e, Score::Declared).unwrap().position - 9.0).abs() < 1e-12);
        for s in [Score::Half, Score::Double, Score::Uncorrelated] {
            assert_eq!(mean_nees(&e, s), None);
        }
        assert_eq!(mean_nees(&[], Score::Declared), None);
    }

    fn cells_with(nees: MeanNees, half: f64, double: f64) -> Vec<NeesCell> {
        let position = |p| MeanNees {
            position: p,
            pose: None,
        };
        let run = NeesRun {
            seed: 0,
            frames: 240,
            window_frames: 240,
            stopped: false,
            nees: Some(nees),
            nees_half_sigma: Some(position(half)),
            nees_double_sigma: Some(position(double)),
            nees_rest: Some(nees),
            scenario_failures: Vec::new(),
            wall_s: 0.0,
        };
        CELLS
            .iter()
            .map(|c| NeesCell {
                name: c.name.to_owned(),
                runs: vec![run.clone(); 4],
            })
            .collect()
    }

    /// The expected values pass every check that has a value, a wrong sigma fails N1, and a
    /// score that would also be accepted with half or double sigma fails N3.
    #[test]
    fn the_checks_accept_what_the_adr_accepts() {
        let verdicts = |cells: &[NeesCell]| -> Vec<(String, NeesVerdict)> {
            checks(cells, true)
                .into_iter()
                .map(|c| (c.gate, c.verdict))
                .collect()
        };
        let nees = |position, pose| MeanNees {
            position,
            pose: Some(pose),
        };
        let good = verdicts(&cells_with(nees(2.5, 4.0), 7.0, 0.7));
        assert_eq!(good.len(), 4 * 3 + 4 + 2 + 3 + 1 + 6 * 2);
        for (gate, verdict) in &good {
            let undecided = *verdict == NeesVerdict::Undecided;
            assert!(*verdict == NeesVerdict::Pass || undecided && gate == "N5");
        }
        assert_eq!(
            good.iter()
                .filter(|v| v.1 == NeesVerdict::Undecided)
                .count(),
            1
        );
        let of = |cells: &[NeesCell], gate: &str| -> Vec<NeesVerdict> {
            let all = verdicts(cells).into_iter();
            all.filter(|v| v.0 == gate).map(|v| v.1).collect()
        };
        let high = cells_with(nees(5.1, 7.1), 7.0, 0.7);
        for gate in ["N1", "N2", "N4", "N6", "N9"] {
            assert!(of(&high, gate).iter().all(|v| *v == NeesVerdict::Fail));
        }
        let low = cells_with(nees(1.1, 1.1), 7.0, 0.7);
        for gate in ["N1", "N2"] {
            assert!(of(&low, gate).iter().all(|v| *v == NeesVerdict::Fail));
        }
        assert!(of(&low, "N9").iter().all(|v| *v == NeesVerdict::Pass));
        let blind = cells_with(nees(2.5, 4.0), 3.0, 3.0);
        assert!(of(&blind, "N3").iter().all(|v| *v == NeesVerdict::Fail));
    }

    #[test]
    fn one_run_without_a_score_leaves_the_cell_undecided() {
        let nees = MeanNees {
            position: 2.5,
            pose: Some(4.0),
        };
        let mut cells = cells_with(nees, 7.0, 0.7);
        cells[0].runs[2].nees = None;
        let first = &checks(&cells, true)[0];
        assert_eq!(first.verdict, NeesVerdict::Undecided);
        assert_eq!((first.mean, first.ci95), (None, None));
    }

    /// One of four runs is missing. Some resamples do not hold it, so the interval with 0 for it
    /// ends at the value of the others.
    #[test]
    fn a_check_that_fails_even_with_zero_for_the_missing_run_is_a_failure() {
        let checks_with = |position, stops: bool| {
            let nees = MeanNees {
                position,
                pose: Some(4.0),
            };
            let mut cells = cells_with(nees, 3.0, 0.7);
            let run = &mut cells[0].runs[2];
            if stops {
                run.stopped = true;
            } else {
                run.nees = None;
            }
            checks(&cells, true)
        };
        for stops in [false, true] {
            let high = &checks_with(5.1, stops)[0];
            assert_eq!(high.verdict, NeesVerdict::Fail);
            let [lo, hi] = high.ci95_missing_as_zero.expect("one run is missing");
            assert!(lo < 3.0 && (hi - 5.1).abs() < 1e-12, "{lo} to {hi}");
            // Below the lower limit only because of the 0, so this is not certain.
            let low = &checks_with(1.3, stops)[0];
            assert!(low.ci95_missing_as_zero.expect("missing")[0] < POSITION_NEES[0]);
            assert_eq!(low.verdict, NeesVerdict::Undecided);
        }
        // N3 has to be outside the range, and the missing run could still take it there.
        let all = checks_with(2.5, true);
        assert_eq!(all[1].gate, "N3");
        assert_eq!(all[1].verdict, NeesVerdict::Undecided);
        let other = all.iter().find(|c| c.cell == CELLS[1].name).unwrap();
        assert_eq!(other.ci95_missing_as_zero, None, "it has all its runs");
    }

    #[test]
    fn the_gate_has_one_verdict_and_the_pilot_and_the_baseline_have_none() {
        use NeesVerdict::{Fail, Pass, Undecided};
        let nees = MeanNees {
            position: 2.5,
            pose: Some(4.0),
        };
        let one = checks(&cells_with(nees, 7.0, 0.7), true).remove(0);
        let report = |seeds, verdicts: &[NeesVerdict]| NeesGateReport {
            seeds,
            reports_constant_errors: true,
            checks: verdicts
                .iter()
                .map(|&verdict| NeesCheck {
                    verdict,
                    ..one.clone()
                })
                .collect(),
            cells: Vec::new(),
        };
        for seeds in SeedSet::ALL {
            let gate = !matches!(seeds, SeedSet::Pilot | SeedSet::Baseline);
            for (verdicts, expected, text) in [
                (&[Pass, Pass][..], Pass, "**Gate: passed.**"),
                (&[Pass, Undecided], Undecided, "**Gate: undecided"),
                (&[Undecided, Fail, Pass], Fail, "**Gate: FAILED.**"),
            ] {
                let r = report(seeds, verdicts);
                assert_eq!(r.verdict(), gate.then_some(expected));
                let text = if gate { text } else { "Not a verdict" };
                assert!(format_nees_gate_markdown(&r).contains(text));
            }
        }
    }

    /// The scored part of an incomplete run looks normal, so the value stays in the report, but
    /// nothing is decided on it. Other cells are not affected.
    #[test]
    fn a_run_that_stops_locks_late_or_scores_too_few_frames_leaves_the_cell_undecided() {
        let nees = MeanNees {
            position: 2.5,
            pose: Some(4.0),
        };
        let verdict = |edit: &dyn Fn(&mut NeesRun)| {
            let mut cells = cells_with(nees, 7.0, 0.7);
            edit(&mut cells[0].runs[2]);
            let all = checks(&cells, true);
            assert!(all[0].ci95.is_some());
            let name = |c: &&NeesCheck| c.cell == cells[0].name;
            let own: BTreeSet<_> = all.iter().filter(name).map(|c| c.verdict as u8).collect();
            assert_eq!(own.len(), 1, "all checks of the cell");
            let next = all.iter().find(|c| c.cell == cells[1].name).unwrap();
            assert_eq!(next.verdict, NeesVerdict::Pass);
            all[0].verdict
        };
        assert_eq!(verdict(&|r| r.frames = 216), NeesVerdict::Pass);
        assert_eq!(verdict(&|r| r.frames = 215), NeesVerdict::Undecided);
        assert_eq!(verdict(&|r| r.stopped = true), NeesVerdict::Undecided);
        // Every frame after a late lock is scored, but there are few of them.
        let late = |n| verdict(&move |r| (r.frames, r.window_frames) = (n, n));
        assert_eq!(late(192), NeesVerdict::Pass);
        assert_eq!(late(191), NeesVerdict::Undecided);
    }

    /// The camera delivers nothing after a random frame, with this seed inside the window: the few frames scored before give a normal
    /// NEES, but the run is not complete.
    #[test]
    fn a_run_whose_images_end_early_is_not_complete() {
        let cell = cell_of(Gate::N1);
        let run = |lose: bool| {
            let mut cfg = run_config(cell, SeedSet::Pilot.seed(cell.scene, 1)).unwrap();
            cfg.duration_s = 5.0;
            if lose {
                cfg.timing.burst_drop = Some(BurstDropModel {
                    enter_drop_prob: 0.008,
                    recover_prob: 1e-9,
                });
            }
            run_of(&cfg, Instant::now()).unwrap().0
        };
        let full = run(false);
        assert!(full.is_complete(90), "{full:?}");
        assert_eq!((full.frames, full.window_frames), (90, 90));
        let short = run(true);
        assert_eq!(short.window_frames, 90);
        assert!((1..81).contains(&short.frames), "{}", short.frames);
        assert!(short.nees.is_some());
        assert!(!short.is_complete(90));
    }

    #[test]
    fn the_planned_window_is_that_of_the_preset() {
        for cell in &CELLS {
            let fixed = cell.scene == Scene::StaticCamera;
            assert_eq!(planned_frames(cell), if fixed { 1 } else { 240 });
        }
    }

    /// First seeds of the studies, tests and presets before this one.
    const EARLIER: [u64; 19] = [
        1, 100, 300, 400, 500, 700, 881, 1000, 6700, 6900, 7000, 8800, 9100, 24_000, 26_700,
        42_000, 45_000, 90_001, 138_509,
    ];

    #[test]
    fn no_seed_is_used_twice() {
        let kinds = [
            StudyKind::DynamicEstimator,
            StudyKind::StereoPoseReach,
            StudyKind::StereoGlare,
            StudyKind::PhotometricPolarization,
            StudyKind::BoundMpc,
            StudyKind::FovGovernor,
            StudyKind::G7Feedforward,
            StudyKind::G7Photometric,
            StudyKind::G7Realistic,
        ];
        let bases = EARLIER
            .into_iter()
            .chain(kinds.map(StudyConfig::default_base_seed));
        let mut used: BTreeSet<u64> = bases
            .flat_map(|b| (0..200).flat_map(move |k| [b + k, b + k * SEED_STRIDE]))
            .collect();
        for set in SeedSet::ALL {
            let (moving, fixed) = (set.runs(Gate::N5), set.runs(Gate::N6));
            assert!(
                moving >= set.runs(Gate::N1),
                "N5 uses the seeds of the others"
            );
            let seeds: BTreeSet<u64> = (0..moving)
                .map(|k| set.seed(Scene::Housing, k))
                .chain((0..fixed).map(|k| set.seed(Scene::StaticCamera, k)))
                .collect();
            // The first seed is that of both kinds of cell.
            assert_eq!(seeds.len(), moving + fixed - 1, "{set:?}");
            for seed in seeds {
                assert!(used.insert(seed), "{set:?}: {seed}");
            }
        }
    }

    #[test]
    fn the_seeds_belong_to_one_follower() {
        for set in SeedSet::ALL {
            let (filter_only, both) = match set {
                SeedSet::Pilot => (true, true),
                SeedSet::Baseline => (true, false),
                _ => (false, true),
            };
            let ok = |reports, missing: &[String]| set.check_follower(reports, missing).is_ok();
            assert_eq!(ok(false, &[]), filter_only, "{set:?}");
            assert_eq!(ok(true, &[]), both, "{set:?}");
            // A gate with a check that has no score could not pass.
            let spends = both && set != SeedSet::Pilot;
            assert_eq!(ok(true, &["N5".to_owned()]), both && !spends, "{set:?}");
        }
    }

    /// N5 needs the constant covariance without its correlations, which no run reports yet.
    #[test]
    fn a_check_without_a_score_is_found_before_the_gate() {
        let nees = MeanNees {
            position: 2.5,
            pose: Some(4.0),
        };
        let run = cells_with(nees, 7.0, 0.7)[0].runs[0].clone();
        for cell in &CELLS {
            let missing = checks_without_score(cell, &run);
            if cell.gate == Gate::N5 {
                assert_eq!(missing, ["N5 (position, correlations dropped)"]);
            } else {
                assert!(missing.is_empty(), "{missing:?}");
            }
        }
    }
}
