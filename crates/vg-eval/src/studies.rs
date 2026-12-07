//! Reproducible multi-seed comparative studies following the T9 statistical protocol (C9).

use anyhow::Result;
use serde::{Deserialize, Serialize};
use vg_control::{
    AdaptiveIbvsConfig, BoundMpcConfig, FovGovernorConfig, GuidanceLawKind, UncertaintyPolicy,
};
use vg_core::StereoRigMode;
use vg_sim::{ObjectMotion, PhotometricPolarization, Shading};

use crate::metrics::{wilson_interval_95, wilson_lower_95_one_sided};
use crate::pose_reach::run_pose_reach;
use crate::runner::run_scenario;
use crate::scenarios::{ScenarioConfig, ScenarioId};

/// Available multi-seed repository studies replacing scratch programs (`C9` / `T9`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum StudyKind {
    /// Glare-avoidance heuristic tilt vs fixed perpendicular view (`F17`, `G5`, seeds `505 + k*7919`).
    ActiveView,
    /// Un-confounded uncertainty policy ablation (`H13`, `F18`, `P6`, seeds `406 + k*7919`).
    UncertaintyAblation,
    /// Dynamic contour filter off vs on on `e3_dynamic_constant_velocity` and `e3_dynamic_sinusoidal` (`H26`, `G4`).
    DynamicEstimator,
    /// Monocular vs WristStereo vs CeilingStereo on elevated+tilted G1 pose reach (`F21`).
    StereoPoseReach,
    /// Monocular fixed/active-tilt vs WristStereo passive binocular fallback on `e4_active_glare_avoidance` (`F21`).
    StereoGlare,
    /// Unpolarized vs cross-polarized coaxial ring light on brushed steel (`E4PhotometricMetallicGlare` vs `E4PhotometricCrossPolarized`).
    PhotometricPolarization,
    /// Fixed-Jacobian IBVS vs Online Composite Jacobian Adaptive IBVS on calibration mismatch (`LIT-008`).
    AdaptiveIbvs,
    /// Standard contour follower vs BoundMPC corridor-and-integral governor on sharp L-bracket corners (`LIT-009`, `F7`).
    BoundMpc,
    /// Unconstrained PBVS vs FOV-safe Reference Governor on wide starts (`LIT-010`, `G1`).
    FovGovernor,
}

impl StudyKind {
    /// Parse a CLI study slug.
    #[must_use]
    pub fn parse(slug: &str) -> Option<Self> {
        match slug {
            "active-view" | "active_view" => Some(Self::ActiveView),
            "uncertainty-ablation" | "uncertainty_ablation" => Some(Self::UncertaintyAblation),
            "dynamic-estimator" | "dynamic_estimator" => Some(Self::DynamicEstimator),
            "stereo-pose-reach" | "stereo_pose_reach" => Some(Self::StereoPoseReach),
            "stereo-glare" | "stereo_glare" => Some(Self::StereoGlare),
            "photometric-polarization" | "photometric_polarization" => {
                Some(Self::PhotometricPolarization)
            }
            "adaptive-ibvs" | "adaptive_ibvs" => Some(Self::AdaptiveIbvs),
            "bound-mpc" | "bound_mpc" => Some(Self::BoundMpc),
            "fov-governor" | "fov_governor" => Some(Self::FovGovernor),
            _ => None,
        }
    }

    /// Canonical CLI slug.
    #[must_use]
    pub const fn slug(self) -> &'static str {
        match self {
            Self::ActiveView => "active-view",
            Self::UncertaintyAblation => "uncertainty-ablation",
            Self::DynamicEstimator => "dynamic-estimator",
            Self::StereoPoseReach => "stereo-pose-reach",
            Self::StereoGlare => "stereo-glare",
            Self::PhotometricPolarization => "photometric-polarization",
            Self::AdaptiveIbvs => "adaptive-ibvs",
            Self::BoundMpc => "bound-mpc",
            Self::FovGovernor => "fov-governor",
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
}

impl StudyConfig {
    /// Default base seed matching the repository scenario for `kind`.
    #[must_use]
    pub const fn default_base_seed(kind: StudyKind) -> u64 {
        match kind {
            StudyKind::ActiveView | StudyKind::StereoGlare => 505,
            StudyKind::UncertaintyAblation => 406,
            StudyKind::DynamicEstimator => 301,
            StudyKind::StereoPoseReach => 702,
            StudyKind::PhotometricPolarization => 407,
            StudyKind::AdaptiveIbvs => 703,
            StudyKind::BoundMpc => 401,
            StudyKind::FovGovernor => 705,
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

/// Compute `(mean, std_err, [ci_lo, ci_hi])` for 95% confidence using Student's t.
#[must_use]
pub fn mean_ci_95(samples: &[f64]) -> (f64, f64, [f64; 2]) {
    let n = samples.len();
    if n == 0 {
        return (0.0, 0.0, [0.0, 0.0]);
    }
    let nf = n as f64;
    let mean = samples.iter().sum::<f64>() / nf;
    if n < 2 {
        return (mean, 0.0, [mean, mean]);
    }
    let var = samples.iter().map(|v| (v - mean).powi(2)).sum::<f64>() / (nf - 1.0);
    let se = (var / nf).sqrt();
    let half = t_crit_95(n - 1) * se;
    (mean, se, [mean - half, mean + half])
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
    /// Mean cross-track RMS across trials (mm).
    pub ct_rms_mean_mm: f64,
    /// 95% CI on mean cross-track RMS (mm).
    pub ct_rms_ci95_mm: [f64; 2],
    /// Mean yaw RMS across trials (deg).
    pub yaw_rms_mean_deg: f64,
    /// Mean path completion fraction (`final_progress_frac`).
    pub progress_mean: f64,
    /// Mean `Hold` fraction (`hold_fraction`).
    pub hold_fraction_mean: f64,
    /// Mean control jerk RMS (`rad/s^3`).
    pub jerk_mean_rad_s3: f64,
    /// Mean observation quality across frames (`quality`).
    pub mean_quality: f64,
    /// Mean per-frame NEES across trials (when present).
    pub nees_mean: Option<f64>,
    /// Mean per-frame 95% lateral coverage (%) across trials (when present).
    pub lat_coverage_95_pct: Option<f64>,
    /// Pooled Wilson 95% CI on lateral coverage (%) across all distinct frames in all trials.
    pub lat_coverage_95_ci_pct: Option<[f64; 2]>,
    /// Total wall time over all trials (ms).
    pub total_wall_ms: f64,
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
    /// Mean cross-track RMS reduction `baseline - candidate` (mm; positive = candidate lower).
    pub mean_ct_margin_mm: f64,
    /// 95% CI on paired cross-track RMS margin (mm).
    pub mean_ct_margin_ci95_mm: [f64; 2],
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

struct TrialAgg {
    passed: bool,
    ct_rms: f64,
    yaw_rms: f64,
    progress: f64,
    hold_frac: f64,
    jerk: f64,
    quality: f64,
    nees: Option<f64>,
    lat_cov_pct: Option<f64>,
    covered_frames: usize,
    total_frames: usize,
    wall_ms: f64,
}

fn eval_trial(cfg: &ScenarioConfig) -> Result<TrialAgg> {
    if cfg.pose_reach.is_some() {
        let out = run_pose_reach(cfg)?;
        let s = &out.log.summary;
        let m = &out.report.metrics;
        let mut quals = Vec::new();
        for st in &out.log.steps {
            if st.observation.seq.is_some() {
                quals.push(st.observation.quality);
            }
        }
        let quality = if quals.is_empty() {
            0.0
        } else {
            quals.iter().sum::<f64>() / quals.len() as f64
        };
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
    let quality = if quals.is_empty() {
        0.0
    } else {
        quals.iter().sum::<f64>() / quals.len() as f64
    };
    let n_frames = s.uncertainty_frame_count;
    let k_cov = s
        .uncertainty_coverage_95_pct
        .map_or(0, |pct| ((pct / 100.0) * n_frames as f64).round() as usize);
    Ok(TrialAgg {
        passed: s.success,
        ct_rms: s.cross_track_rms_mm,
        yaw_rms: s.yaw_rms_deg,
        progress: s.final_progress_frac,
        hold_frac: s.hold_fraction,
        jerk: s.control_jerk_rms_rad_s3,
        quality,
        nees: s.nees_mean,
        lat_cov_pct: s.uncertainty_coverage_95_pct,
        covered_frames: k_cov,
        total_frames: n_frames,
        wall_ms: s.total_wall_time_ms,
    })
}

fn summarize_arm(label: impl Into<String>, trials: &[TrialAgg]) -> StudyArmSummary {
    let n = trials.len();
    let pass_count = trials.iter().filter(|t| t.passed).count();
    let ct: Vec<f64> = trials.iter().map(|t| t.ct_rms).collect();
    let yaw: Vec<f64> = trials.iter().map(|t| t.yaw_rms).collect();
    let prog: Vec<f64> = trials.iter().map(|t| t.progress).collect();
    let hold: Vec<f64> = trials.iter().map(|t| t.hold_frac).collect();
    let jerk: Vec<f64> = trials.iter().map(|t| t.jerk).collect();
    let qual: Vec<f64> = trials.iter().map(|t| t.quality).collect();
    let nees_v: Vec<f64> = trials.iter().filter_map(|t| t.nees).collect();
    let cov_v: Vec<f64> = trials.iter().filter_map(|t| t.lat_cov_pct).collect();
    let (ct_mean, _, ct_ci) = mean_ci_95(&ct);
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
        ct_rms_mean_mm: ct_mean,
        ct_rms_ci95_mm: ct_ci,
        yaw_rms_mean_deg: mean_ci_95(&yaw).0,
        progress_mean: mean_ci_95(&prog).0,
        hold_fraction_mean: mean_ci_95(&hold).0,
        jerk_mean_rad_s3: mean_ci_95(&jerk).0,
        mean_quality: mean_ci_95(&qual).0,
        nees_mean: if nees_v.is_empty() {
            None
        } else {
            Some(mean_ci_95(&nees_v).0)
        },
        lat_coverage_95_pct: if cov_v.is_empty() {
            None
        } else {
            Some(mean_ci_95(&cov_v).0)
        },
        lat_coverage_95_ci_pct: pooled_ci,
        total_wall_ms: trials.iter().map(|t| t.wall_ms).sum(),
    }
}

fn pair_arms(
    label: impl Into<String>,
    baseline: &[TrialAgg],
    candidate: &[TrialAgg],
) -> PairedStudyComparison {
    let margins: Vec<f64> = baseline
        .iter()
        .zip(candidate)
        .map(|(b, c)| b.ct_rms - c.ct_rms)
        .collect();
    let wins = margins.iter().filter(|&&m| m > 1e-12).count();
    let losses = margins.iter().filter(|&&m| m < -1e-12).count();
    let non_ties = wins + losses;
    let p_val = exact_sign_test_p_value(wins, non_ties);
    let (mean_m, _, ci) = mean_ci_95(&margins);
    PairedStudyComparison {
        label: label.into(),
        candidate_wins: wins,
        non_ties,
        sign_test_p_value: p_val,
        mean_ct_margin_mm: mean_m,
        mean_ct_margin_ci95_mm: ci,
    }
}

/// Execute a reproducible multi-seed study under the T9 statistical protocol.
pub fn run_study(cfg: &StudyConfig) -> Result<StudyReport> {
    let n = cfg.seeds.max(1);
    match cfg.kind {
        StudyKind::ActiveView => {
            let mut fixed_trials = Vec::with_capacity(n);
            let mut active_trials = Vec::with_capacity(n);
            for k in 0..n {
                let seed = cfg.base_seed + (k as u64) * cfg.seed_stride;
                let mut fixed = ScenarioConfig {
                    seed,
                    ..ScenarioConfig::preset(ScenarioId::E4ActiveGlareAvoidance)
                };
                fixed.render.shading = cfg.shading;
                fixed.contour.active_view.enabled = false;
                let mut active = ScenarioConfig {
                    seed,
                    ..ScenarioConfig::preset(ScenarioId::E4ActiveGlareAvoidance)
                };
                active.render.shading = cfg.shading;
                active.contour.active_view.enabled = true;
                fixed_trials.push(eval_trial(&fixed)?);
                active_trials.push(eval_trial(&active)?);
            }
            Ok(StudyReport {
                config: *cfg,
                arms: vec![
                    summarize_arm("fixed_view", &fixed_trials),
                    summarize_arm("active_view", &active_trials),
                ],
                comparisons: vec![pair_arms(
                    "active_view vs fixed_view",
                    &fixed_trials,
                    &active_trials,
                )],
            })
        }
        StudyKind::UncertaintyAblation => {
            let mut nom_trials = Vec::with_capacity(n);
            let mut heur_trials = Vec::with_capacity(n);
            let mut cov_trials = Vec::with_capacity(n);
            for k in 0..n {
                let seed = cfg.base_seed + (k as u64) * cfg.seed_stride;
                let make = |policy: UncertaintyPolicy| {
                    let mut c = ScenarioConfig {
                        seed,
                        ..ScenarioConfig::preset(ScenarioId::E4UncertaintyAblation)
                    };
                    c.render.shading = cfg.shading;
                    c.reject_glare_stations = true;
                    c.contour.uncertainty_policy = policy;
                    c
                };
                nom_trials.push(eval_trial(&make(UncertaintyPolicy::Nominal))?);
                heur_trials.push(eval_trial(&make(
                    UncertaintyPolicy::HeuristicConfidenceGate,
                ))?);
                cov_trials.push(eval_trial(&make(UncertaintyPolicy::CovarianceAware))?);
            }
            Ok(StudyReport {
                config: *cfg,
                arms: vec![
                    summarize_arm("nominal", &nom_trials),
                    summarize_arm("heuristic_gate", &heur_trials),
                    summarize_arm("covariance_aware", &cov_trials),
                ],
                comparisons: vec![
                    pair_arms("covariance_aware vs nominal", &nom_trials, &cov_trials),
                    pair_arms("heuristic_gate vs nominal", &nom_trials, &heur_trials),
                ],
            })
        }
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
                    off.contour.use_delay_filter = false;
                    let mut on = ScenarioConfig {
                        seed,
                        ..ScenarioConfig::preset(id)
                    };
                    on.render.shading = cfg.shading;
                    on.contour.use_delay_filter = true;
                    off_trials.push(eval_trial(&off)?);
                    on_trials.push(eval_trial(&on)?);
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
                    c.part_elevation_mm = 60.0;
                    c.part_tilt_deg = [6.0, -4.0];
                    if let Some(pr) = c.pose_reach.as_mut() {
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
            let mut tilt_trials = Vec::with_capacity(n);
            let mut wrist_trials = Vec::with_capacity(n);
            for k in 0..n {
                let seed = cfg.base_seed + (k as u64) * cfg.seed_stride;
                let make = |active_tilt: bool, rig: StereoRigMode| {
                    let mut c = ScenarioConfig {
                        seed,
                        ..ScenarioConfig::preset(ScenarioId::E4ActiveGlareAvoidance)
                    };
                    c.render.shading = cfg.shading;
                    c.contour.active_view.enabled = active_tilt;
                    c.stereo_rig = rig;
                    c
                };
                fixed_trials.push(eval_trial(&make(false, StereoRigMode::Mono))?);
                tilt_trials.push(eval_trial(&make(true, StereoRigMode::Mono))?);
                wrist_trials.push(eval_trial(&make(false, StereoRigMode::WristStereo))?);
            }
            Ok(StudyReport {
                config: *cfg,
                arms: vec![
                    summarize_arm("mono_fixed", &fixed_trials),
                    summarize_arm("mono_active_tilt", &tilt_trials),
                    summarize_arm("wrist_stereo", &wrist_trials),
                ],
                comparisons: vec![
                    pair_arms("wrist_stereo vs mono_fixed", &fixed_trials, &wrist_trials),
                    pair_arms(
                        "wrist_stereo vs mono_active_tilt",
                        &tilt_trials,
                        &wrist_trials,
                    ),
                ],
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
                    c
                };
                unpol_trials.push(eval_trial(&make(PhotometricPolarization::Unpolarized))?);
                cross_trials.push(eval_trial(&make(PhotometricPolarization::CrossPolarized))?);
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
        StudyKind::AdaptiveIbvs => {
            let mut fixed_trials = Vec::with_capacity(n);
            let mut adapt_trials = Vec::with_capacity(n);
            for k in 0..n {
                let seed = cfg.base_seed + (k as u64) * cfg.seed_stride;
                let make = |adaptive: bool| {
                    let mut c = ScenarioConfig {
                        seed,
                        ..ScenarioConfig::preset(ScenarioId::G1PoseReachCalibMismatch)
                    };
                    c.render.shading = cfg.shading;
                    // Test severe hand-eye rotational mismatch where fixed-Jacobian IBVS degrades.
                    c.calibration_mismatch.eih_dx_mm = 4.0;
                    c.calibration_mismatch.eih_dy_mm = -3.0;
                    c.calibration_mismatch.eih_dz_mm = 5.0;
                    c.calibration_mismatch.eih_dyaw_deg = 65.0;
                    if let Some(pr) = c.pose_reach.as_mut() {
                        pr.law = GuidanceLawKind::Ibvs;
                        if adaptive {
                            pr.adaptive_ibvs = AdaptiveIbvsConfig {
                                enabled: true,
                                gain: c.ibvs.gain,
                                interaction_damping: c.ibvs.interaction_damping,
                                ..AdaptiveIbvsConfig::default()
                            };
                        }
                    }
                    c
                };
                fixed_trials.push(eval_trial(&make(false))?);
                adapt_trials.push(eval_trial(&make(true))?);
            }
            Ok(StudyReport {
                config: *cfg,
                arms: vec![
                    summarize_arm("fixed_ibvs", &fixed_trials),
                    summarize_arm("adaptive_ibvs", &adapt_trials),
                ],
                comparisons: vec![pair_arms(
                    "adaptive_ibvs vs fixed_ibvs",
                    &fixed_trials,
                    &adapt_trials,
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
                    c.contour.nominal_speed_m_s = 0.065;
                    if bound_mpc_on {
                        c.contour.bound_mpc = BoundMpcConfig {
                            enabled: true,
                            ..BoundMpcConfig::default()
                        };
                    }
                    c
                };
                nom_trials.push(eval_trial(&make(false))?);
                mpc_trials.push(eval_trial(&make(true))?);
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
                    if let Some(pr) = c.pose_reach.as_mut() {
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
    }
}

/// Format [`StudyReport`] as a Markdown summary table with T9 confidence bounds and paired tests.
#[must_use]
pub fn format_study_markdown(r: &StudyReport) -> String {
    let mut out = String::new();
    out.push_str(&format!(
        "Study: `{}` | Tier B ({:?}) | N={} (base_seed={}, stride={})\n\n",
        r.config.kind.slug(),
        r.config.shading,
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
        out.push_str(&format!(
            "| `{}` | {}/{} ({:.1}%) | {:.3} [{:.3}, {:.3}] | {:.2} | {:.3} | {:.3} | {:.1} | {} | {} | {:.2} |\n",
            a.label,
            a.pass_count,
            a.trials,
            a.pass_lower_95_pct,
            a.ct_rms_mean_mm,
            a.ct_rms_ci95_mm[0],
            a.ct_rms_ci95_mm[1],
            a.yaw_rms_mean_deg,
            a.progress_mean,
            a.hold_fraction_mean,
            a.jerk_mean_rad_s3,
            nees_str,
            cov_str,
            a.total_wall_ms / 1000.0,
        ));
    }
    if !r.comparisons.is_empty() {
        out.push_str("\nPaired comparisons (positive margin = candidate lower CT RMS):\n");
        for c in &r.comparisons {
            out.push_str(&format!(
                "- `{}`: wins {}/{} (two-sided sign p = {:.4}), mean margin {:+.3} mm (95% CI [{:+.3}, {:+.3}])\n",
                c.label,
                c.candidate_wins,
                c.non_ties,
                c.sign_test_p_value,
                c.mean_ct_margin_mm,
                c.mean_ct_margin_ci95_mm[0],
                c.mean_ct_margin_ci95_mm[1],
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

        let (m, _, mci) = mean_ci_95(&[1.0, 2.0, 3.0, 4.0]);
        assert!((m - 2.5).abs() < 1e-9);
        assert!(mci[0] < 2.5 && mci[1] > 2.5);
    }
}
