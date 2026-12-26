//! Reproducible multi-seed comparative studies following the T9 statistical protocol (C9).

use anyhow::{Context, Result};
use serde::{Deserialize, Serialize};
use vg_control::{BoundMpcConfig, ContourControlConfig, FovGovernorConfig, GuidanceLawKind};
use vg_core::StereoRigMode;
use vg_sim::{ObjectMotion, PhotometricPolarization, PlanarShape, Shading};

use vg_core::{ControllerStatus, DeterministicRng, ExperimentLog, Pose2D};
use vg_eval::object_follow::{PoseErrorStats, run_object_follow};
use vg_eval::run_pose_reach;
use vg_eval::run_scenario;
use vg_eval::{ScenarioConfig, ScenarioId};
use vg_eval::{wilson_interval_95, wilson_lower_95_one_sided};

use crate::scene_draw::{SceneSampling, draw_planar_scene};

/// Available multi-seed repository studies replacing scratch programs (`C9` / `T9`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum StudyKind {
    /// Dynamic contour filter off vs on on `e3_dynamic_constant_velocity` and `e3_dynamic_sinusoidal` (`H26`, `G4`).
    DynamicEstimator,
    /// Monocular vs WristStereo vs CeilingStereo on elevated+tilted G1 pose reach (`F21`).
    StereoPoseReach,
    /// Monocular fixed view vs WristStereo passive binocular fallback on `e4_specular_glare` (`F21`).
    StereoGlare,
    /// Unpolarized vs cross-polarized coaxial ring light on brushed steel (`E4PhotometricMetallicGlare` vs `E4PhotometricCrossPolarized`).
    PhotometricPolarization,
    /// Standard contour follower vs BoundMPC corridor-and-integral governor at 65 mm/s on a static part (`LIT-009`, `F7`): the
    /// preset's kidney, or a drawn part with [`SceneSampling::PerSeed`].
    BoundMpc,
    /// Unconstrained PBVS vs FOV-safe Reference Governor on wide starts (`LIT-010`, `G1`).
    FovGovernor,
    /// G7 object follower with vs without velocity feedforward on `g7_dome_conveyor_wobble`,
    /// with a seeded placement of the moving workpiece (`F26`, ADR 0016). The error is the
    /// steady follow RMS at the workpiece.
    G7Feedforward,
    /// G7 housing follower on the lit model vs the photometric model (machined aluminium,
    /// panel shadows, EMVA 1288 sensor): `g7_housing_turntable` vs
    /// `g7_housing_turntable_photometric` (matte ceramic table) with a seeded placement of the
    /// workpiece, and a third arm with the photometric default dark anodised table. Besides
    /// the follow RMS it reports the estimate RMS (position and rotation), the lost frames
    /// after lock-on and the unscored trials.
    G7Photometric,
    /// G7 dome and housing with realistic latency, servo lag, joint and hand-eye errors, one at
    /// a time and together (`F43`, [`crate::scene_draw`]).
    G7Realistic,
}

impl StudyKind {
    /// Parse a CLI study slug.
    #[must_use]
    pub fn parse(slug: &str) -> Option<Self> {
        match slug {
            "dynamic-estimator" | "dynamic_estimator" => Some(Self::DynamicEstimator),
            "stereo-pose-reach" | "stereo_pose_reach" => Some(Self::StereoPoseReach),
            "stereo-glare" | "stereo_glare" => Some(Self::StereoGlare),
            "photometric-polarization" | "photometric_polarization" => {
                Some(Self::PhotometricPolarization)
            }
            "bound-mpc" | "bound_mpc" => Some(Self::BoundMpc),
            "fov-governor" | "fov_governor" => Some(Self::FovGovernor),
            "g7-feedforward" | "g7_feedforward" => Some(Self::G7Feedforward),
            "g7-photometric" | "g7_photometric" => Some(Self::G7Photometric),
            "g7-realistic" | "g7_realistic" => Some(Self::G7Realistic),
            _ => None,
        }
    }

    /// Canonical CLI slug.
    #[must_use]
    pub const fn slug(self) -> &'static str {
        match self {
            Self::DynamicEstimator => "dynamic-estimator",
            Self::StereoPoseReach => "stereo-pose-reach",
            Self::StereoGlare => "stereo-glare",
            Self::PhotometricPolarization => "photometric-polarization",
            Self::BoundMpc => "bound-mpc",
            Self::FovGovernor => "fov-governor",
            Self::G7Feedforward => "g7-feedforward",
            Self::G7Photometric => "g7-photometric",
            Self::G7Realistic => "g7-realistic",
        }
    }
}

/// Configuration for [`run_study`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct StudyConfig {
    /// Which comparative study to execute.
    pub kind: StudyKind,
    /// Number of paired random seeds (`N`).
    pub seeds: usize,
    /// First seed; seed `k` is `base_seed + k * seed_stride`.
    pub base_seed: u64,
    /// Prime stride between seeds (`7919` by default).
    pub seed_stride: u64,
    /// Tier B shading model (`Lit` is current ADR 0012 default).
    pub shading: Shading,
    /// Scenes of the contour studies (dynamic estimator, stereo glare, polarisation, BoundMPC).
    /// The other studies draw the start pose or the placement per seed in any case.
    #[serde(default)]
    pub scenes: SceneSampling,
}

impl StudyConfig {
    /// Default base seed matching the repository scenario for `kind`.
    #[must_use]
    pub const fn default_base_seed(kind: StudyKind) -> u64 {
        match kind {
            StudyKind::StereoGlare => 505,
            StudyKind::DynamicEstimator => 301,
            StudyKind::StereoPoseReach => 702,
            StudyKind::PhotometricPolarization => 407,
            StudyKind::BoundMpc => 401,
            StudyKind::FovGovernor => 705,
            StudyKind::G7Feedforward => 771,
            StudyKind::G7Photometric => 775,
            StudyKind::G7Realistic => 43_000,
        }
    }
}

/// Exact two-sided binomial sign-test p-value for `wins` out of `non_ties` paired trials.
#[must_use]
pub fn exact_sign_test_p_value(wins: usize, non_ties: usize) -> f64 {
    if non_ties == 0 {
        return 1.0;
    }
    let tail_start = wins.max(non_ties - wins);
    // Compute C(n, k) * 2^-n recursively in float to avoid overflow up to large N.
    let mut prob = (0..non_ties).fold(1.0_f64, |acc, _| acc * 0.5);
    let mut tail = if tail_start == 0 { 1.0 } else { 0.0 };
    if tail_start == non_ties {
        return (2.0 * prob).min(1.0);
    }
    for k in 1..=non_ties {
        prob = prob * ((non_ties - k + 1) as f64) / (k as f64);
        if k >= tail_start {
            tail += prob;
        }
    }
    (2.0 * tail).min(1.0)
}

/// Critical t-value for two-sided 95% CI with `df` degrees of freedom.
fn t_crit_95(df: usize) -> f64 {
    const TABLE: [f64; 30] = [
        12.706, 4.303, 3.182, 2.776, 2.571, 2.447, 2.365, 2.306, 2.262, 2.228, 2.201, 2.179, 2.160,
        2.145, 2.131, 2.120, 2.110, 2.101, 2.093, 2.086, 2.080, 2.074, 2.069, 2.064, 2.060, 2.056,
        2.052, 2.048, 2.045, 2.042,
    ];
    if df == 0 {
        return 1.959_963_984_540_054;
    }
    if df <= 30 {
        TABLE[df - 1]
    } else {
        1.959_963_984_540_054
    }
}

/// Mean and its 95 % interval (Student's t). `None` for an empty sample, never a mean of 0.
#[must_use]
pub(crate) fn mean_ci_95(samples: &[f64]) -> Option<(f64, [f64; 2])> {
    let n = samples.len();
    if n == 0 {
        return None;
    }
    let nf = n as f64;
    let mean = samples.iter().sum::<f64>() / nf;
    if n < 2 {
        return Some((mean, [mean, mean]));
    }
    let var = samples.iter().map(|v| (v - mean).powi(2)).sum::<f64>() / (nf - 1.0);
    let half = t_crit_95(n - 1) * (var / nf).sqrt();
    Some((mean, [mean - half, mean + half]))
}

/// Summary of one policy/variant arm inside a [`StudyReport`].
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct StudyArmSummary {
    /// Human-readable arm label.
    pub label: String,
    /// Pass count out of `trials`.
    pub pass_count: usize,
    /// Number of trials.
    pub trials: usize,
    /// 95% one-sided Wilson lower bound on pass rate (%).
    pub pass_lower_95_pct: f64,
    /// Mean cross-track RMS across the scored trials (mm); `None` when no trial was scored
    /// (object follow: every trial unscored, see [`Self::unscored`]).
    pub ct_rms_mean_mm: Option<f64>,
    /// 95% CI on mean cross-track RMS (mm); `None` as [`Self::ct_rms_mean_mm`].
    pub ct_rms_ci95_mm: Option<[f64; 2]>,
    /// Mean yaw RMS across the scored trials (deg); `None` as [`Self::ct_rms_mean_mm`].
    pub yaw_rms_mean_deg: Option<f64>,
    /// Mean path completion fraction (`final_progress_frac`) of the trials that have one.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub progress_mean: Option<f64>,
    /// Mean `Hold` fraction (`hold_fraction`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub hold_fraction_mean: Option<f64>,
    /// Mean control jerk RMS over the trials that measured it (`rad/s^3`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub jerk_mean_rad_s3: Option<f64>,
    /// Mean observation quality across frames (`quality`). Absent when no trial had a frame.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mean_quality: Option<f64>,
    /// Mean per-frame NEES across trials (when present).
    pub nees_mean: Option<f64>,
    /// Mean per-frame 95% lateral coverage (%) across trials (when present).
    pub lat_coverage_95_pct: Option<f64>,
    /// Pooled Wilson 95% CI on lateral coverage (%) across all distinct frames in all trials.
    pub lat_coverage_95_ci_pct: Option<[f64; 2]>,
    /// Total wall time over all trials (ms).
    pub total_wall_ms: f64,
    /// Object follow: mean pose-estimate RMS against the true object (mm, deg) over the
    /// trials with an estimate to score; absent when no trial has one.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub est_rms_mean: Option<[f64; 2]>,
    /// Object follow: lost or ambiguous frames after lock-on, summed over the trials, and the
    /// frames after lock-on.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lost_after_lock: Option<[usize; 2]>,
    /// Object follow: trials that never locked on.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub never_locked: Option<usize>,
    /// Trials without an error to score. Object follow: never locked on, or no frame in the
    /// steady window. Contour on a drawn scene: stopped, or too little of the contour. Their errors are infinite: they lose every paired comparison
    /// and are left out of the means.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub unscored: Option<usize>,
    /// Every trial, in seed order (JSON only).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub per_trial: Vec<StudyTrialRow>,
}

/// One trial of an arm.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct StudyTrialRow {
    /// All gates of the preset passed.
    pub passed: bool,
    /// The controller latched `Stopped`.
    pub stopped: bool,
    /// Time of the stop (s) and the controller's reason (contour and pose-reach runs).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stop: Option<(f64, String)>,
    /// The drawn part (contour studies with a new scene per seed).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub part: Option<PlanarShape>,
    /// Error the arms are compared on (mm, deg); absent for an unscored trial.
    pub error_mm_deg: Option<[f64; 2]>,
    /// Object follow: estimate error (mm, deg).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub estimate_mm_deg: Option<[f64; 2]>,
    /// Object follow: the run locked on.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub locked: Option<bool>,
    /// Share of the contour covered, or progress of the task; absent for a task without an end.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub progress: Option<f64>,
    /// Mean NEES.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub nees: Option<f64>,
}

/// Paired comparison (`baseline` minus `candidate`, positive = candidate has lower error).
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct PairedStudyComparison {
    /// Pair description (`baseline vs candidate`).
    pub label: String,
    /// Baseline wins / Candidate wins / Ties.
    pub candidate_wins: usize,
    /// Non-tie trial count.
    pub non_ties: usize,
    /// Exact two-sided sign-test p-value.
    pub sign_test_p_value: f64,
    /// Mean paired margin `baseline - candidate` of the compared error (cross-track RMS
    /// unless the label says otherwise), in [`Self::unit`]; positive = candidate lower. Over
    /// the pairs where both trials were scored; `None` when no pair was. Read from the former
    /// name `mean_ct_margin_mm` too.
    #[serde(alias = "mean_ct_margin_mm")]
    pub mean_margin: Option<f64>,
    /// 95% CI on [`Self::mean_margin`], in [`Self::unit`]; `None` as the mean.
    #[serde(alias = "mean_ct_margin_ci95_mm")]
    pub mean_margin_ci95: Option<[f64; 2]>,
    /// Unit of the margin: `mm` (follow or position RMS) or `deg` (rotation RMS).
    #[serde(default = "unit_mm")]
    pub unit: String,
    /// Pairs left out of the mean margin because an arm has no finite error (an unscored
    /// trial); the sign test counts them as a loss for that arm (a tie when both are).
    #[serde(default, skip_serializing_if = "is_zero")]
    pub unscored_pairs: usize,
}

fn unit_mm() -> String {
    "mm".to_owned()
}

#[allow(clippy::trivially_copy_pass_by_ref)]
const fn is_zero(n: &usize) -> bool {
    *n == 0
}

/// Complete reproducible multi-seed study report.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct StudyReport {
    /// Configuration used.
    pub config: StudyConfig,
    /// Per-arm aggregated metrics.
    pub arms: Vec<StudyArmSummary>,
    /// Paired seed-by-seed comparisons.
    pub comparisons: Vec<PairedStudyComparison>,
}

pub(crate) struct TrialAgg {
    passed: bool,
    ct_rms: f64,
    yaw_rms: f64,
    progress: Option<f64>,
    hold_frac: f64,
    jerk: Option<f64>,
    quality: Option<f64>,
    nees: Option<f64>,
    lat_cov_pct: Option<f64>,
    covered_frames: usize,
    total_frames: usize,
    wall_ms: f64,
    /// The controller latched `Stopped`.
    stopped: bool,
    /// Time and reason of the stop, where the log tells.
    stop: Option<(f64, String)>,
    /// The drawn part.
    part: Option<PlanarShape>,
    /// Object follow only.
    object: Option<ObjectTrialExtra>,
}

/// Object-follow columns of a trial.
#[derive(Clone, Copy)]
struct ObjectTrialExtra {
    est_rms_mm: f64,
    est_rms_deg: f64,
    lost_after_lock: usize,
    after_lock: usize,
    locked: bool,
}

impl TrialAgg {
    /// RMS position error of the object estimate (mm); infinite when there is none.
    pub(crate) fn estimate_mm(&self) -> f64 {
        self.object.map_or(f64::INFINITY, |o| o.est_rms_mm)
    }
}

/// The controller settings of a contour preset.
fn contour(cfg: &mut ScenarioConfig) -> &mut ContourControlConfig {
    &mut cfg.planar_mut().expect("a contour preset").contour
}

/// One contour trial on the scene of `scenes`. On a drawn scene a run that latched a stop or
/// covered less than [`MIN_SCORED_PROGRESS`] of the contour has no error to score: it would
/// otherwise win with the short stretch it managed.
fn eval_contour_trial(mut cfg: ScenarioConfig, scenes: SceneSampling) -> Result<TrialAgg> {
    if scenes == SceneSampling::Fixed {
        return eval_trial(&cfg);
    }
    draw_planar_scene(&mut cfg);
    let mut t = eval_trial(&cfg)?;
    t.part = cfg
        .planar()
        .and_then(|run| Some(run.custom_scene.as_ref()?.primary.clone()));
    if t.stopped || t.progress.is_none_or(|p| p < MIN_SCORED_PROGRESS) {
        t.ct_rms = f64::INFINITY;
        t.yaw_rms = f64::INFINITY;
    }
    Ok(t)
}

pub(crate) fn eval_trial(cfg: &ScenarioConfig) -> Result<TrialAgg> {
    if cfg.object_follow().is_some() {
        // Error columns: steady follow RMS at the workpiece (mm, deg); NEES of the filter.
        let out = run_object_follow(cfg)?;
        let s = &out.log.summary;
        let r = &out.report;
        // A trial that never locks on, or has no frame in the steady window, has no error
        // to score: infinite, never a win.
        let mm_deg = |e: Option<PoseErrorStats>| {
            e.map_or((f64::INFINITY, f64::INFINITY), |e| (e.rms_mm, e.rms_deg))
        };
        let (ct_rms, yaw_rms) = mm_deg(r.follow);
        let (est_rms_mm, est_rms_deg) = mm_deg(r.estimate);
        return Ok(TrialAgg {
            passed: s.success,
            ct_rms,
            yaw_rms,
            progress: s.final_progress_frac,
            hold_frac: s.hold_fraction,
            jerk: s.control_jerk_rms_rad_s3,
            quality: (r.frames.total > 0)
                .then_some(r.frames.tracked as f64 / r.frames.total as f64),
            nees: r.nees_mean,
            // The report's coverage is that of the whole pose, not of a lateral interval.
            lat_cov_pct: None,
            covered_frames: 0,
            total_frames: 0,
            wall_ms: s.total_wall_time_ms,
            stopped: r.stopped,
            stop: None,
            part: None,
            object: Some(ObjectTrialExtra {
                est_rms_mm,
                est_rms_deg,
                lost_after_lock: r.frames.lost_after_lock,
                after_lock: r.frames.after_lock,
                locked: r.lock_time_s.is_some(),
            }),
        });
    }
    if cfg.pose_reach().is_some() {
        let out = run_pose_reach(cfg)?;
        let s = &out.log.summary;
        let m = &out.report.metrics;
        let mut quals = Vec::new();
        for st in &out.log.steps {
            if st.observation.seq.is_some() {
                quals.push(st.observation.quality);
            }
        }
        let quality = mean_ci_95(&quals).map(|(m, _)| m);
        return Ok(TrialAgg {
            passed: m.success,
            ct_rms: m.final_pos_err_mm,
            yaw_rms: m.final_rot_err_deg,
            progress: s.final_progress_frac,
            hold_frac: s.hold_fraction,
            jerk: s.control_jerk_rms_rad_s3,
            quality,
            nees: None,
            lat_cov_pct: None,
            covered_frames: 0,
            total_frames: 0,
            wall_ms: s.total_wall_time_ms,
            stopped: latched_stop(&out.log).is_some(),
            stop: latched_stop(&out.log),
            part: None,
            object: None,
        });
    }
    let log = run_scenario(cfg)?;
    let s = &log.summary;
    let mut quals = Vec::new();
    for st in &log.steps {
        if st.observation.seq.is_some() {
            quals.push(st.observation.quality);
        }
    }
    let quality = mean_ci_95(&quals).map(|(m, _)| m);
    let n_frames = s.uncertainty_frame_count;
    let k_cov = s
        .uncertainty_coverage_95_pct
        .map_or(0, |pct| ((pct / 100.0) * n_frames as f64).round() as usize);
    Ok(TrialAgg {
        passed: s.success,
        ct_rms: s.cross_track_rms_mm.unwrap_or(f64::INFINITY),
        yaw_rms: s.yaw_rms_deg.unwrap_or(f64::INFINITY),
        progress: s.final_progress_frac,
        hold_frac: s.hold_fraction,
        jerk: s.control_jerk_rms_rad_s3,
        quality,
        nees: s.nees_mean,
        lat_cov_pct: s.uncertainty_coverage_95_pct,
        covered_frames: k_cov,
        total_frames: n_frames,
        wall_ms: s.total_wall_time_ms,
        stopped: latched_stop(&log).is_some(),
        stop: latched_stop(&log),
        part: None,
        object: None,
    })
}

fn latched_stop(log: &ExperimentLog) -> Option<(f64, String)> {
    log.steps
        .iter()
        .find(|s| s.command.status == ControllerStatus::Stopped)
        .map(|s| (s.sim_time_s, s.command.reason.clone().unwrap_or_default()))
}

pub(crate) fn summarize_arm(label: impl Into<String>, trials: &[TrialAgg]) -> StudyArmSummary {
    let n = trials.len();
    let pass_count = trials.iter().filter(|t| t.passed).count();
    // Means over the scored trials (an unscored object-follow trial has infinite errors).
    let finite = |v: f64| v.is_finite().then_some(v);
    let ct: Vec<f64> = trials.iter().filter_map(|t| finite(t.ct_rms)).collect();
    let yaw: Vec<f64> = trials.iter().filter_map(|t| finite(t.yaw_rms)).collect();
    let prog: Vec<f64> = trials.iter().filter_map(|t| t.progress).collect();
    let hold: Vec<f64> = trials.iter().map(|t| t.hold_frac).collect();
    let jerk: Vec<f64> = trials.iter().filter_map(|t| t.jerk).collect();
    let qual: Vec<f64> = trials.iter().filter_map(|t| t.quality).collect();
    let nees_v: Vec<f64> = trials.iter().filter_map(|t| t.nees).collect();
    let cov_v: Vec<f64> = trials.iter().filter_map(|t| t.lat_cov_pct).collect();
    let ct_stats = mean_ci_95(&ct);
    let object: Option<Vec<ObjectTrialExtra>> = trials.iter().map(|t| t.object).collect();
    let total_frames: usize = trials.iter().map(|t| t.total_frames).sum();
    let covered_frames: usize = trials.iter().map(|t| t.covered_frames).sum();
    let pooled_ci = if total_frames > 0 {
        let b = wilson_interval_95(covered_frames, total_frames);
        Some([b[0] * 100.0, b[1] * 100.0])
    } else {
        None
    };
    StudyArmSummary {
        label: label.into(),
        pass_count,
        trials: n,
        pass_lower_95_pct: wilson_lower_95_one_sided(pass_count, n) * 100.0,
        ct_rms_mean_mm: ct_stats.map(|(m, _)| m),
        ct_rms_ci95_mm: ct_stats.map(|(_, ci)| ci),
        yaw_rms_mean_deg: mean_ci_95(&yaw).map(|(m, _)| m),
        progress_mean: mean_ci_95(&prog).map(|(m, _)| m),
        hold_fraction_mean: mean_ci_95(&hold).map(|(m, _)| m),
        jerk_mean_rad_s3: mean_ci_95(&jerk).map(|(m, _)| m),
        mean_quality: mean_ci_95(&qual).map(|(m, _)| m),
        nees_mean: mean_ci_95(&nees_v).map(|(m, _)| m),
        lat_coverage_95_pct: mean_ci_95(&cov_v).map(|(m, _)| m),
        lat_coverage_95_ci_pct: pooled_ci,
        total_wall_ms: trials.iter().map(|t| t.wall_ms).sum(),
        est_rms_mean: object.as_ref().and_then(|o| {
            let mm: Vec<f64> = o.iter().filter_map(|e| finite(e.est_rms_mm)).collect();
            let deg: Vec<f64> = o.iter().filter_map(|e| finite(e.est_rms_deg)).collect();
            Some([mean_ci_95(&mm)?.0, mean_ci_95(&deg)?.0])
        }),
        lost_after_lock: object.as_ref().map(|o| {
            [
                o.iter().map(|e| e.lost_after_lock).sum(),
                o.iter().map(|e| e.after_lock).sum(),
            ]
        }),
        never_locked: object
            .as_ref()
            .map(|o| o.iter().filter(|e| !e.locked).count()),
        unscored: Some(trials.iter().filter(|t| !t.ct_rms.is_finite()).count())
            .filter(|n| *n > 0 || object.is_some()),
        per_trial: trials
            .iter()
            .map(|t| {
                let pair =
                    |mm: f64, deg: f64| (mm.is_finite() && deg.is_finite()).then_some([mm, deg]);
                StudyTrialRow {
                    passed: t.passed,
                    stopped: t.stopped,
                    stop: t.stop.clone(),
                    part: t.part.clone(),
                    error_mm_deg: pair(t.ct_rms, t.yaw_rms),
                    estimate_mm_deg: t.object.and_then(|o| pair(o.est_rms_mm, o.est_rms_deg)),
                    locked: t.object.map(|o| o.locked),
                    progress: t.progress,
                    nees: t.nees,
                }
            })
            .collect(),
    }
}

pub(crate) fn pair_arms(
    label: impl Into<String>,
    baseline: &[TrialAgg],
    candidate: &[TrialAgg],
) -> PairedStudyComparison {
    pair_arms_by(label, baseline, candidate, "mm", |t| t.ct_rms)
}

/// [`pair_arms`] on another per-trial error, in `unit`. An infinite error (an unscored trial)
/// loses to any finite one and ties another infinite one; such pairs are left out of the
/// mean margin.
pub(crate) fn pair_arms_by(
    label: impl Into<String>,
    baseline: &[TrialAgg],
    candidate: &[TrialAgg],
    unit: &str,
    error: impl Fn(&TrialAgg) -> f64,
) -> PairedStudyComparison {
    let pairs: Vec<(f64, f64)> = baseline
        .iter()
        .zip(candidate)
        .map(|(b, c)| (error(b), error(c)))
        .collect();
    // `b - c` is `+inf` when only the baseline is unscored, `-inf` when only the candidate
    // is, and NaN (a tie) when both are.
    let wins = pairs.iter().filter(|(b, c)| b - c > 1e-12).count();
    let losses = pairs.iter().filter(|(b, c)| b - c < -1e-12).count();
    let non_ties = wins + losses;
    let p_val = exact_sign_test_p_value(wins, non_ties);
    let margins: Vec<f64> = pairs
        .iter()
        .filter(|(b, c)| b.is_finite() && c.is_finite())
        .map(|(b, c)| b - c)
        .collect();
    let stats = mean_ci_95(&margins);
    PairedStudyComparison {
        label: label.into(),
        candidate_wins: wins,
        non_ties,
        sign_test_p_value: p_val,
        mean_margin: stats.map(|(m, _)| m),
        mean_margin_ci95: stats.map(|(_, ci)| ci),
        unit: unit.to_owned(),
        unscored_pairs: pairs.len() - margins.len(),
    }
}

/// Where the part of an object-follow scenario starts.
fn station(cfg: &ScenarioConfig) -> Result<Pose2D> {
    let spec = cfg.object_follow().context("the task is another one")?;
    Ok(spec.initial_object_pose)
}

/// Execute a reproducible multi-seed study under the T9 statistical protocol.
pub fn run_study(cfg: &StudyConfig) -> Result<StudyReport> {
    let n = cfg.seeds.max(1);
    match cfg.kind {
        StudyKind::DynamicEstimator => {
            let mut arms = Vec::new();
            let mut comparisons = Vec::new();
            for id in [
                ScenarioId::E3DynamicConstantVelocity,
                ScenarioId::E3DynamicSinusoidal,
            ] {
                let mut off_trials = Vec::with_capacity(n);
                let mut on_trials = Vec::with_capacity(n);
                for k in 0..n {
                    let seed = cfg.base_seed + (k as u64) * cfg.seed_stride;
                    let mut off = ScenarioConfig {
                        seed,
                        ..ScenarioConfig::preset(id)
                    };
                    off.render.shading = cfg.shading;
                    contour(&mut off).use_delay_filter = false;
                    let mut on = ScenarioConfig {
                        seed,
                        ..ScenarioConfig::preset(id)
                    };
                    on.render.shading = cfg.shading;
                    contour(&mut on).use_delay_filter = true;
                    off_trials.push(eval_contour_trial(off, cfg.scenes)?);
                    on_trials.push(eval_contour_trial(on, cfg.scenes)?);
                }
                arms.push(summarize_arm(
                    format!("{}:filter_off", id.slug()),
                    &off_trials,
                ));
                arms.push(summarize_arm(
                    format!("{}:filter_on", id.slug()),
                    &on_trials,
                ));
                comparisons.push(pair_arms(
                    format!("{}: filter_on vs filter_off", id.slug()),
                    &off_trials,
                    &on_trials,
                ));
            }
            Ok(StudyReport {
                config: *cfg,
                arms,
                comparisons,
            })
        }
        StudyKind::StereoPoseReach => {
            let mut mono_trials = Vec::with_capacity(n);
            let mut wrist_trials = Vec::with_capacity(n);
            let mut ceil_trials = Vec::with_capacity(n);
            for k in 0..n {
                let seed = cfg.base_seed + (k as u64) * cfg.seed_stride;
                let make = |rig: StereoRigMode| {
                    let mut c = ScenarioConfig {
                        seed,
                        ..ScenarioConfig::preset(ScenarioId::G1PoseReachNominal)
                    };
                    c.render.shading = cfg.shading;
                    c.stereo_rig = rig;
                    if let Some(pr) = c.pose_reach_mut() {
                        pr.part_elevation_mm = 60.0;
                        pr.part_tilt_deg = [6.0, -4.0];
                        pr.law = GuidanceLawKind::Pbvs;
                    }
                    c
                };
                mono_trials.push(eval_trial(&make(StereoRigMode::Mono))?);
                wrist_trials.push(eval_trial(&make(StereoRigMode::WristStereo))?);
                ceil_trials.push(eval_trial(&make(StereoRigMode::CeilingStereo))?);
            }
            Ok(StudyReport {
                config: *cfg,
                arms: vec![
                    summarize_arm("mono", &mono_trials),
                    summarize_arm("wrist_stereo", &wrist_trials),
                    summarize_arm("ceiling_stereo", &ceil_trials),
                ],
                comparisons: vec![
                    pair_arms("wrist_stereo vs mono", &mono_trials, &wrist_trials),
                    pair_arms("ceiling_stereo vs mono", &mono_trials, &ceil_trials),
                ],
            })
        }
        StudyKind::StereoGlare => {
            let mut fixed_trials = Vec::with_capacity(n);
            let mut wrist_trials = Vec::with_capacity(n);
            for k in 0..n {
                let seed = cfg.base_seed + (k as u64) * cfg.seed_stride;
                let make = |rig: StereoRigMode| {
                    let mut c = ScenarioConfig {
                        seed,
                        ..ScenarioConfig::preset(ScenarioId::E4SpecularGlare)
                    };
                    c.render.shading = cfg.shading;
                    c.stereo_rig = rig;
                    c
                };
                fixed_trials.push(eval_contour_trial(make(StereoRigMode::Mono), cfg.scenes)?);
                wrist_trials.push(eval_contour_trial(
                    make(StereoRigMode::WristStereo),
                    cfg.scenes,
                )?);
            }
            Ok(StudyReport {
                config: *cfg,
                arms: vec![
                    summarize_arm("mono_fixed", &fixed_trials),
                    summarize_arm("wrist_stereo", &wrist_trials),
                ],
                comparisons: vec![pair_arms(
                    "wrist_stereo vs mono_fixed",
                    &fixed_trials,
                    &wrist_trials,
                )],
            })
        }
        StudyKind::PhotometricPolarization => {
            let mut unpol_trials = Vec::with_capacity(n);
            let mut cross_trials = Vec::with_capacity(n);
            for k in 0..n {
                let seed = cfg.base_seed + (k as u64) * cfg.seed_stride;
                let make = |pol: PhotometricPolarization| {
                    let mut c = ScenarioConfig {
                        seed,
                        ..ScenarioConfig::preset(ScenarioId::E4PhotometricMetallicGlare)
                    };
                    c.render.shading = Shading::Photometric;
                    c.render.photometric.polarization = pol;
                    // The glare preset's gate expects a stop; the cross-polarised arm must track.
                    if pol == PhotometricPolarization::CrossPolarized {
                        c.gate =
                            ScenarioConfig::preset(ScenarioId::E4PhotometricCrossPolarized).gate;
                    }
                    c
                };
                unpol_trials.push(eval_contour_trial(
                    make(PhotometricPolarization::Unpolarized),
                    cfg.scenes,
                )?);
                cross_trials.push(eval_contour_trial(
                    make(PhotometricPolarization::CrossPolarized),
                    cfg.scenes,
                )?);
            }
            Ok(StudyReport {
                config: *cfg,
                arms: vec![
                    summarize_arm("unpolarized", &unpol_trials),
                    summarize_arm("cross_polarized", &cross_trials),
                ],
                comparisons: vec![pair_arms(
                    "cross_polarized vs unpolarized",
                    &unpol_trials,
                    &cross_trials,
                )],
            })
        }
        StudyKind::BoundMpc => {
            let mut nom_trials = Vec::with_capacity(n);
            let mut mpc_trials = Vec::with_capacity(n);
            for k in 0..n {
                let seed = cfg.base_seed + (k as u64) * cfg.seed_stride;
                let make = |bound_mpc_on: bool| {
                    let mut c = ScenarioConfig {
                        seed,
                        ..ScenarioConfig::preset(ScenarioId::E4EyeInHandContourFollow)
                    };
                    c.render.shading = cfg.shading;
                    c.object_motion = ObjectMotion::Static;
                    contour(&mut c).nominal_speed_m_s = 0.065;
                    if bound_mpc_on {
                        contour(&mut c).bound_mpc = BoundMpcConfig {
                            enabled: true,
                            ..BoundMpcConfig::default()
                        };
                    }
                    c
                };
                nom_trials.push(eval_contour_trial(make(false), cfg.scenes)?);
                mpc_trials.push(eval_contour_trial(make(true), cfg.scenes)?);
            }
            Ok(StudyReport {
                config: *cfg,
                arms: vec![
                    summarize_arm("nominal_contour", &nom_trials),
                    summarize_arm("bound_mpc", &mpc_trials),
                ],
                comparisons: vec![pair_arms(
                    "bound_mpc vs nominal_contour",
                    &nom_trials,
                    &mpc_trials,
                )],
            })
        }
        StudyKind::FovGovernor => {
            let mut pbvs_trials = Vec::with_capacity(n);
            let mut gov_trials = Vec::with_capacity(n);
            for k in 0..n {
                let seed = cfg.base_seed + (k as u64) * cfg.seed_stride;
                let make = |gov_on: bool| {
                    let mut c = ScenarioConfig {
                        seed,
                        ..ScenarioConfig::preset(ScenarioId::G1PoseReachWideStart)
                    };
                    c.render.shading = cfg.shading;
                    if let Some(pr) = c.pose_reach_mut() {
                        pr.law = GuidanceLawKind::Pbvs;
                        if gov_on {
                            pr.fov_governor = FovGovernorConfig {
                                enabled: true,
                                ..FovGovernorConfig::default()
                            };
                        }
                    }
                    c
                };
                pbvs_trials.push(eval_trial(&make(false))?);
                gov_trials.push(eval_trial(&make(true))?);
            }
            Ok(StudyReport {
                config: *cfg,
                arms: vec![
                    summarize_arm("pbvs_ungoverned", &pbvs_trials),
                    summarize_arm("pbvs_fov_governed", &gov_trials),
                ],
                comparisons: vec![pair_arms(
                    "pbvs_fov_governed vs pbvs_ungoverned",
                    &pbvs_trials,
                    &gov_trials,
                )],
            })
        }
        StudyKind::G7Feedforward => {
            let mut fb_trials = Vec::with_capacity(n);
            let mut ff_trials = Vec::with_capacity(n);
            for k in 0..n {
                let seed = cfg.base_seed + (k as u64) * cfg.seed_stride;
                // Seeded placement of the workpiece at t = 0 (both arms identical): ±20 mm,
                // ±30° about the preset station. The run is told only the station, so the search
                // and the start camera do not know the offset. Render noise follows the seed.
                let mut rng = DeterministicRng::new(seed).fork(0x6700_57D7);
                let base = ScenarioConfig::preset(ScenarioId::G7DomeConveyorWobble);
                let p0 = station(&base)?;
                let placed = Pose2D {
                    x_m: p0.x_m + rng.uniform_range(-0.020, 0.020),
                    y_m: p0.y_m + rng.uniform_range(-0.020, 0.020),
                    yaw_rad: p0.yaw_rad + rng.uniform_range(-30.0, 30.0).to_radians(),
                };
                let make = |feedforward: bool| {
                    let mut c = ScenarioConfig {
                        seed,
                        ..base.clone()
                    };
                    c.render.shading = cfg.shading;
                    if let Some(of) = c.object_follow_mut() {
                        of.initial_object_pose = placed;
                        of.station = Some(p0);
                        of.follow.feedforward = feedforward;
                    }
                    c
                };
                fb_trials.push(eval_trial(&make(false))?);
                ff_trials.push(eval_trial(&make(true))?);
            }
            Ok(StudyReport {
                config: *cfg,
                arms: vec![
                    summarize_arm("feedback_only", &fb_trials),
                    summarize_arm("feedback_plus_feedforward", &ff_trials),
                ],
                comparisons: vec![pair_arms(
                    "feedback_plus_feedforward vs feedback_only",
                    &fb_trials,
                    &ff_trials,
                )],
            })
        }
        StudyKind::G7Realistic => crate::g7_realistic::run(cfg),
        StudyKind::G7Photometric => {
            // Arms: the lit and photometric presets, and three isolation arms on the lit
            // preset: the photometric preset's lens PSF, noise matched to the photometric
            // sensor at the part, and both.
            const ARMS: [&str; 5] = [
                "lit",
                "photometric",
                "lit_lens_psf",
                "lit_photometric_noise",
                "lit_lens_psf_photometric_noise",
            ];
            let mut trials: Vec<Vec<TrialAgg>> =
                ARMS.iter().map(|_| Vec::with_capacity(n)).collect();
            for k in 0..n {
                let seed = cfg.base_seed + (k as u64) * cfg.seed_stride;
                // Seeded placement of the workpiece at t = 0 (every arm identical), as in
                // `G7Feedforward`: ±20 mm, ±30° about the preset station. The run is told
                // only the station. The twins share the station, the motion and the gates.
                let mut rng = DeterministicRng::new(seed).fork(0x6700_57D7);
                let p0 = station(&ScenarioConfig::preset(ScenarioId::G7HousingTurntable))?;
                let placed = Pose2D {
                    x_m: p0.x_m + rng.uniform_range(-0.020, 0.020),
                    y_m: p0.y_m + rng.uniform_range(-0.020, 0.020),
                    yaw_rad: p0.yaw_rad + rng.uniform_range(-30.0, 30.0).to_radians(),
                };
                let make = |id: ScenarioId| {
                    let mut c = ScenarioConfig {
                        seed,
                        ..ScenarioConfig::preset(id)
                    };
                    if let Some(of) = c.object_follow_mut() {
                        of.initial_object_pose = placed;
                        of.station = Some(p0);
                    }
                    c
                };
                let lit = make(ScenarioId::G7HousingTurntable);
                let photo = make(ScenarioId::G7HousingTurntablePhotometric);
                let mut lit_psf = lit.clone();
                lit_psf.render.lit_lens_psf = true;
                lit_psf.render.photometric = photo.render.photometric.clone();
                let quiet = |mut c: ScenarioConfig| {
                    c.render.noise_std_dn = PHOTOMETRIC_MATCHED_NOISE_DN;
                    c
                };
                let configs = [
                    lit.clone(),
                    photo,
                    lit_psf.clone(),
                    quiet(lit),
                    quiet(lit_psf),
                ];
                for (arm, c) in trials.iter_mut().zip(&configs) {
                    arm.push(eval_trial(c)?);
                }
            }
            let (lit_trials, photo_trials) = (&trials[0], &trials[1]);
            let position = |t: &TrialAgg| t.object.map_or(f64::INFINITY, |o| o.est_rms_mm);
            let compare = |label: &str, arm: &[TrialAgg]| {
                vec![
                    pair_arms(format!("follow RMS: {label} vs lit"), lit_trials, arm),
                    pair_arms_by(
                        format!("estimate RMS (position): {label} vs lit"),
                        lit_trials,
                        arm,
                        "mm",
                        position,
                    ),
                    pair_arms_by(
                        format!("estimate RMS (rotation): {label} vs lit"),
                        lit_trials,
                        arm,
                        "deg",
                        |t| t.object.map_or(f64::INFINITY, |o| o.est_rms_deg),
                    ),
                ]
            };
            let mut comparisons = compare(ARMS[1], photo_trials);
            for (&label, arm) in ARMS.iter().zip(&trials).skip(2) {
                comparisons.extend(compare(label, arm));
                comparisons.push(pair_arms_by(
                    format!("estimate RMS (position): {label} vs photometric"),
                    photo_trials,
                    arm,
                    "mm",
                    position,
                ));
            }
            Ok(StudyReport {
                config: *cfg,
                arms: ARMS
                    .iter()
                    .zip(&trials)
                    .map(|(&label, arm)| summarize_arm(label, arm))
                    .collect(),
                comparisons,
            })
        }
    }
}

/// Least share of the contour a drawn scene's run must cover to be scored (the presets' gate).
const MIN_SCORED_PROGRESS: f64 = 0.15;

/// Gaussian noise (DN) of the `g7-photometric` isolation arms: the photometric sensor's noise
/// on the part at the preset's 0.4 ms exposure (about 48 grey levels, 6.2 ke⁻: shot noise
/// 79 e⁻ and read noise 3.1 e⁻ at 129 e⁻ per level, 0.61 levels; the lit preset adds 2.0).
const PHOTOMETRIC_MATCHED_NOISE_DN: f64 = 0.6;

/// What the Markdown shows for a mean over no scored trial.
const NO_SCORED_TRIALS: &str = "no scored trials (n = 0)";

/// Format [`StudyReport`] as a Markdown summary table with T9 confidence bounds and paired tests.
#[must_use]
pub fn format_study_markdown(r: &StudyReport) -> String {
    let mut out = String::new();
    // The photometric study's arms set their own shading.
    let shading = if r.config.kind == StudyKind::G7Photometric {
        "Lit vs Photometric".to_owned()
    } else {
        format!("{:?}", r.config.shading)
    };
    out.push_str(&format!(
        "Study: `{}` | Tier B ({}){} | N={} (base_seed={}, stride={})\n\n",
        r.config.kind.slug(),
        shading,
        match r.config.scenes {
            SceneSampling::Fixed => "",
            SceneSampling::PerSeed => " | new scene per seed",
        },
        r.config.seeds,
        r.config.base_seed,
        r.config.seed_stride
    ));
    out.push_str("| Arm | Pass (LB95%) | CT RMS mean [95% CI] (mm) | Yaw RMS (deg) | Progress | Hold frac | Jerk (rad/s^3) | NEES | Lat Cov95 [95% CI] (%) | Wall (s) |\n");
    out.push_str("|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n");
    for a in &r.arms {
        let nees_str = a
            .nees_mean
            .map_or_else(|| "—".to_owned(), |v| format!("{v:.3}"));
        let cov_str = match (a.lat_coverage_95_pct, a.lat_coverage_95_ci_pct) {
            (Some(c), Some(ci)) => format!("{c:.1} [{:.1}, {:.1}]", ci[0], ci[1]),
            (Some(c), None) => format!("{c:.1}"),
            _ => "—".to_owned(),
        };
        let ct_str = match (a.ct_rms_mean_mm, a.ct_rms_ci95_mm) {
            (Some(m), Some(ci)) => format!("{m:.3} [{:.3}, {:.3}]", ci[0], ci[1]),
            _ => NO_SCORED_TRIALS.to_owned(),
        };
        let yaw_str = a
            .yaw_rms_mean_deg
            .map_or_else(|| "—".to_owned(), |v| format!("{v:.2}"));
        let progress_str = a
            .progress_mean
            .map_or_else(|| "—".to_owned(), |v| format!("{v:.3}"));
        let hold_str = a
            .hold_fraction_mean
            .map_or_else(|| "—".to_owned(), |v| format!("{v:.3}"));
        let jerk_str = a
            .jerk_mean_rad_s3
            .map_or_else(|| "—".to_owned(), |v| format!("{v:.1}"));
        out.push_str(&format!(
            "| `{}` | {}/{} ({:.1}%) | {} | {} | {} | {} | {} | {} | {} | {:.2} |\n",
            a.label,
            a.pass_count,
            a.trials,
            a.pass_lower_95_pct,
            ct_str,
            yaw_str,
            progress_str,
            hold_str,
            jerk_str,
            nees_str,
            cov_str,
            a.total_wall_ms / 1000.0,
        ));
    }
    if r.arms.iter().any(|a| a.never_locked.is_some()) {
        out.push_str(
            "\n| Arm | Estimate RMS (mm / deg) | Lost after lock-on | Never locked | Unscored |\n",
        );
        out.push_str("|---|---:|---:|---:|---:|\n");
        for a in &r.arms {
            if let (Some(l), Some(nl)) = (a.lost_after_lock, a.never_locked) {
                let est = a.est_rms_mean.map_or_else(
                    || NO_SCORED_TRIALS.to_owned(),
                    |e| format!("{:.3} / {:.3}", e[0], e[1]),
                );
                out.push_str(&format!(
                    "| `{}` | {est} | {}/{} | {}/{} | {}/{} |\n",
                    a.label,
                    l[0],
                    l[1],
                    nl,
                    a.trials,
                    a.unscored.unwrap_or(0),
                    a.trials
                ));
            }
        }
        out.push_str(
            "\nUnscored: never locked on or no frame in the steady window; errors infinite (a loss in every pair), left out of the means.\n",
        );
    }
    let unscored: Vec<String> = r
        .arms
        .iter()
        .filter(|a| a.never_locked.is_none())
        .filter_map(|a| Some(format!("`{}` {}/{}", a.label, a.unscored?, a.trials)))
        .collect();
    if !unscored.is_empty() {
        out.push_str(&format!(
            "\nUnscored (stopped, or under {:.0} % of the contour; a loss in every pair, left out of the means): {}\n",
            100.0 * MIN_SCORED_PROGRESS,
            unscored.join(", ")
        ));
    }
    if !r.comparisons.is_empty() {
        out.push_str("\nPaired comparisons (positive margin = candidate lower error):\n");
        for c in &r.comparisons {
            let margin = match (c.mean_margin, c.mean_margin_ci95) {
                (Some(m), Some(ci)) => format!(
                    "mean margin {m:+.3} {} (95% CI [{:+.3}, {:+.3}])",
                    c.unit, ci[0], ci[1]
                ),
                _ => "no scored pairs".to_owned(),
            };
            let unscored = if c.unscored_pairs > 0 {
                format!(
                    " ({} unscored pairs left out of the mean)",
                    c.unscored_pairs
                )
            } else {
                String::new()
            };
            out.push_str(&format!(
                "- `{}`: wins {}/{} (two-sided sign p = {:.4}), {margin}{unscored}\n",
                c.label, c.candidate_wins, c.non_ties, c.sign_test_p_value,
            ));
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn statistical_helpers_match_exact_binomial_and_wilson_bounds() {
        // Two-sided sign test for 6 wins out of 10: p = 0.7539
        let p_6_10 = exact_sign_test_p_value(6, 10);
        assert!((p_6_10 - 0.75390625).abs() < 1e-6, "got {p_6_10}");
        // 10/10 wins -> p = 2 * 2^-10 = 0.001953125
        let p_10_10 = exact_sign_test_p_value(10, 10);
        assert!((p_10_10 - (2.0 / 1024.0)).abs() < 1e-9);

        let ci = wilson_interval_95(95, 100);
        assert!(ci[0] > 0.88 && ci[0] < 0.91 && ci[1] > 0.97 && ci[1] <= 1.0);

        let (m, mci) = mean_ci_95(&[1.0, 2.0, 3.0, 4.0]).unwrap();
        assert!((m - 2.5).abs() < 1e-9);
        assert!(mci[0] < 2.5 && mci[1] > 2.5);
        assert_eq!(mean_ci_95(&[]), None);
    }

    /// An object-follow trial with follow RMS `ct` (mm) and estimate rotation RMS `deg`.
    fn object_trial(ct: f64, deg: f64) -> TrialAgg {
        TrialAgg {
            passed: ct.is_finite(),
            ct_rms: ct,
            yaw_rms: ct,
            progress: None,
            hold_frac: 0.0,
            jerk: None,
            quality: Some(1.0),
            nees: None,
            lat_cov_pct: None,
            covered_frames: 0,
            total_frames: 0,
            wall_ms: 1.0,
            stopped: false,
            stop: None,
            part: None,
            object: Some(ObjectTrialExtra {
                est_rms_mm: ct,
                est_rms_deg: deg,
                lost_after_lock: 0,
                after_lock: 10,
                locked: ct.is_finite(),
            }),
        }
    }

    fn report(arms: Vec<StudyArmSummary>, comparisons: Vec<PairedStudyComparison>) -> String {
        format_study_markdown(&StudyReport {
            config: StudyConfig {
                kind: StudyKind::G7Photometric,
                seeds: 4,
                base_seed: 1,
                seed_stride: 1,
                shading: Shading::Lit,
                scenes: SceneSampling::Fixed,
            },
            arms,
            comparisons,
        })
    }

    /// A trial without a steady window (infinite error) never wins: it loses to a scored
    /// trial, ties another unscored one, and stays out of the means and margins.
    #[test]
    fn unscored_trials_lose_and_stay_out_of_the_means() {
        let inf = f64::INFINITY;
        let base = [
            object_trial(0.2, 0.1),
            object_trial(0.3, 0.1),
            object_trial(inf, inf),
            object_trial(inf, inf),
        ];
        let cand = [
            object_trial(0.1, 0.2),
            object_trial(inf, inf),
            object_trial(0.5, 0.2),
            object_trial(inf, inf),
        ];
        let c = pair_arms("follow", &base, &cand);
        assert_eq!((c.candidate_wins, c.non_ties, c.unscored_pairs), (2, 3, 3));
        assert!((c.mean_margin.unwrap() - 0.1).abs() < 1e-12);
        let d = pair_arms_by("rotation", &base, &cand, "deg", |t| {
            t.object.map_or(inf, |o| o.est_rms_deg)
        });
        assert_eq!((d.candidate_wins, d.non_ties), (1, 3));
        assert!((d.mean_margin.unwrap() + 0.1).abs() < 1e-12);
        let a = summarize_arm("cand", &cand);
        assert_eq!(a.unscored, Some(2));
        assert!((a.ct_rms_mean_mm.unwrap() - 0.3).abs() < 1e-12);
        assert!(a.est_rms_mean.unwrap().iter().all(|v| v.is_finite()));
        let json = serde_json::to_value(&d).expect("serialize");
        assert_eq!(json["unit"], "deg");
        assert!(json.get("mean_ct_margin_mm").is_none(), "{json}");
        let md = report(vec![summarize_arm("base", &base), a], vec![c, d]);
        assert!(md.contains("| 2/4 |"), "{md}");
        assert!(
            md.contains("+0.100 mm") && md.contains("-0.100 deg"),
            "{md}"
        );
        // The margin's unit is in the JSON; a report written before the rename still reads.
        let old: PairedStudyComparison = serde_json::from_str(
            r#"{"label":"a vs b","candidate_wins":3,"non_ties":4,"sign_test_p_value":0.625,
                "mean_ct_margin_mm":0.5,"mean_ct_margin_ci95_mm":[0.1,0.9]}"#,
        )
        .expect("former field names");
        assert_eq!((old.mean_margin, old.unit.as_str()), (Some(0.5), "mm"));
    }

    /// An arm in which no trial was scored reports no mean (not a perfect 0), in the JSON
    /// and in the Markdown, and a comparison without a scored pair reports no margin.
    #[test]
    fn an_arm_without_scored_trials_reports_no_mean() {
        let inf = f64::INFINITY;
        let none = [object_trial(inf, inf), object_trial(inf, inf)];
        let some = [object_trial(0.2, 0.1), object_trial(inf, inf)];
        let a = summarize_arm("none", &none);
        assert_eq!(a.unscored, Some(2));
        assert_eq!(a.ct_rms_mean_mm, None);
        assert_eq!(a.ct_rms_ci95_mm, None);
        assert_eq!(a.yaw_rms_mean_deg, None);
        assert_eq!(a.est_rms_mean, None);
        let json = serde_json::to_value(&a).expect("serialize");
        assert!(json["ct_rms_mean_mm"].is_null(), "{json}");
        assert_eq!(json["unscored"], 2);
        let c = pair_arms("follow", &some, &none);
        assert_eq!((c.candidate_wins, c.non_ties, c.unscored_pairs), (0, 1, 2));
        assert_eq!(c.mean_margin, None);
        let md = report(vec![summarize_arm("some", &some), a], vec![c]);
        assert!(
            md.contains("| `none` | 0/2 (0.0%) | no scored trials (n = 0) |"),
            "{md}"
        );
        assert!(md.contains("no scored pairs"), "{md}");
        assert!(!md.contains("0.000 [0.000, 0.000]"), "{md}");
    }
}
