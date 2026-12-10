//! G8 static-camera guidance study (ADR 0018): N seeded closed-loop runs of a G8 scenario,
//! each with the part at a random position and yaw on the table and the static camera's true
//! pose drawn from its declared calibration uncertainty.
//!
//! Every trial is a full run of the scenario (cold detection, masked tracking, guidance,
//! coasting while the robot hides the part). The pre-registered gates of ADR 0018 are
//! evaluated over the trials; truth only scores.

use std::time::Instant;

use anyhow::{Context, Result, bail};
use serde::{Deserialize, Serialize};
use vg_core::{DeterministicRng, Pose2D};
use vg_eval::{
    OcclusionScore, ScenarioConfig, ScenarioId, run_object_follow, wilson_interval_95,
    wilson_lower_95_one_sided,
};

/// A cold start is confidently wrong when it is not flagged ambiguous and is further than
/// this from the truth (modulo symmetry). Wider than G7's 1.5 mm because the declared
/// calibration error moves a right detection by up to ~1.5 mm (ADR 0018).
pub const G8_WRONG_MM: f64 = 5.0;
/// See [`G8_WRONG_MM`].
pub const G8_WRONG_DEG: f64 = 2.0;

/// Configuration of [`run_static_camera_study`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct StaticStudyConfig {
    /// G8 scenario run in every trial.
    pub scenario: ScenarioId,
    /// Number of trials.
    pub trials: usize,
    /// Seed of trial 0; trial `k` uses `base_seed + k` (placement, calibration error, noise).
    pub base_seed: u64,
    /// Half extent of the random placement around the camera's aim point (mm, both axes).
    pub placement_half_mm: f64,
    /// Draw the static camera's true pose from its declared calibration σ in each trial.
    pub draw_calibration_error: bool,
    /// Hidden joint bias drawn per trial (mrad): every joint gets `±joint_bias_mrad` with a
    /// random sign, replacing the scenario's own bias (the scenario's repeatability is kept).
    /// `None`: the scenario's actuator as it is. Drawn after the placement and the calibration
    /// error, so those are the same as in an arm without it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub joint_bias_mrad: Option<f64>,
    /// Ablation: turn the occluder prediction off (`mask.predict = false`) in every trial.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub no_mask: bool,
}

impl StaticStudyConfig {
    /// The pre-registered study of ADR 0018: 50 trials from seed 8800, ±50 mm, any yaw,
    /// calibration error drawn.
    #[must_use]
    pub const fn new(scenario: ScenarioId) -> Self {
        Self {
            scenario,
            trials: 50,
            base_seed: 8800,
            placement_half_mm: 50.0,
            draw_calibration_error: true,
            joint_bias_mrad: None,
            no_mask: false,
        }
    }
}

/// One trial.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct StaticStudyTrial {
    /// Trial index.
    pub trial: usize,
    /// Seed.
    pub seed: u64,
    /// Placement `[x mm, y mm, yaw deg]` in the table frame.
    pub placement_mm_deg: [f64; 3],
    /// Drawn calibration error: translation (mm) and rotation vector (deg), camera frame.
    pub ext_error_mm_deg: [[f64; 3]; 2],
    /// Hidden joint bias of the run (rad; empty: none).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub joint_bias_rad: Vec<f64>,
    /// The first detection was ambiguous (or found nothing).
    pub cold_ambiguous: bool,
    /// Error of the first detection (mm, deg), if any.
    pub cold_error_mm_deg: Option<[f64; 2]>,
    /// Confidently wrong cold start.
    pub cold_wrong: bool,
    /// Measured object pose error at the last visible frame: position (mm), rotation, tilt
    /// and yaw (deg).
    pub object_mm_rot_tilt_yaw: Option<[f64; 4]>,
    /// Position-block NEES there (filter plus declared systematic covariance).
    pub nees_pos: Option<f64>,
    /// Position-block NEES with the filter's covariance alone.
    #[serde(default)]
    pub nees_pos_filter: Option<f64>,
    /// Final tool error against the true goal (mm, deg).
    pub final_tool_mm_deg: [f64; 2],
    /// Blind share of the captures after lock, by the tracker's verdict (predicted mask).
    pub blind_fraction: f64,
    /// Truth: share of the captures after lock on which the true robot hid the part.
    #[serde(default)]
    pub true_blind_fraction: f64,
    /// The last capture was blind by the tracker's verdict (predicted mask).
    pub hidden_at_end: bool,
    /// Truth: the true robot hid the part at the last capture (the gated statistic).
    #[serde(default)]
    pub true_hidden_at_end: bool,
    /// Hidden share of the samples at the last capture: predicted mask, truth.
    #[serde(default)]
    pub hidden_fraction_end_pred_true: [Option<f64>; 2],
    /// Mask against truth over the tracked captures after lock.
    #[serde(default)]
    pub mask_score: OcclusionScore,
    /// Wall time of the run (s). Not reproducible: left out of the JSON.
    #[serde(skip)]
    pub wall_s: f64,
    /// Run-level gate failures.
    pub failure_reasons: Vec<String>,
}

/// A pre-registered gate and its measured value.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct StaticStudyGate {
    /// Gate name.
    pub name: String,
    /// Threshold, as text.
    pub threshold: String,
    /// Measured value, as text.
    pub measured: String,
    /// Pass.
    pub pass: bool,
}

/// Report of [`run_static_camera_study`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct StaticStudyReport {
    /// Configuration.
    pub config: StaticStudyConfig,
    /// Declared calibration σ (mm, deg).
    pub ext_sigma_mm_deg: [f64; 2],
    /// RMS over trials of the measured object position error (mm).
    pub object_pos_rms_mm: f64,
    /// RMS of the rotation error (deg).
    pub object_rot_rms_deg: f64,
    /// RMS of the tilt error (deg).
    pub object_tilt_rms_deg: f64,
    /// RMS of the yaw error (deg).
    pub object_yaw_rms_deg: f64,
    /// Mean position-block NEES and its count.
    pub nees_pos_mean: f64,
    /// Mean position-block NEES with the filter's covariance alone (no systematic term).
    #[serde(default)]
    pub nees_pos_filter_mean: f64,
    /// Confidently wrong cold starts.
    pub cold_wrong: usize,
    /// Ambiguous cold starts.
    pub cold_ambiguous: usize,
    /// One-sided Wilson 95 % upper bound of the confidently-wrong rate (%).
    pub cold_wrong_upper_95_pct: f64,
    /// Trials with the part hidden at the end by **truth** (the true robot hides more than
    /// `1 − min_visible_fraction` of the true object's samples at the last capture), and its
    /// Wilson 95 % interval (%). The gated statistic.
    pub hidden_at_end: usize,
    /// Trials the tracker itself called blind at the last capture (predicted mask).
    #[serde(default)]
    pub predicted_hidden_at_end: usize,
    /// See `hidden_at_end`.
    pub hidden_ci95_pct: [f64; 2],
    /// Final tool error: RMS, p95 and max (mm) and p95 rotation (deg).
    pub final_tool_rms_mm: f64,
    /// See `final_tool_rms_mm`.
    pub final_tool_p95_mm: f64,
    /// See `final_tool_rms_mm`.
    pub final_tool_max_mm: f64,
    /// See `final_tool_rms_mm`.
    pub final_tool_p95_deg: f64,
    /// Trials within 1.5 mm and its Wilson 95 % interval (%).
    pub final_tool_within: usize,
    /// See `final_tool_within`.
    pub final_tool_within_ci95_pct: [f64; 2],
    /// Mean blind fraction (the tracker's verdict).
    pub blind_fraction_mean: f64,
    /// Mean true blind fraction.
    #[serde(default)]
    pub true_blind_fraction_mean: f64,
    /// Mask against truth, pooled over every trial's tracked captures after lock.
    #[serde(default)]
    pub mask_score: OcclusionScore,
    /// Median wall time per run (s). Not reproducible: left out of the JSON.
    #[serde(skip)]
    pub wall_median_s: f64,
    /// Gates of ADR 0018.
    pub gates: Vec<StaticStudyGate>,
    /// Every trial.
    pub trials: Vec<StaticStudyTrial>,
}

impl StaticStudyReport {
    /// Whether every gate passed.
    #[must_use]
    pub fn passed(&self) -> bool {
        self.gates.iter().all(|g| g.pass)
    }
}

fn rms(v: impl Iterator<Item = f64>) -> f64 {
    let (s, n) = v.fold((0.0, 0usize), |(s, n), x| (s + x * x, n + 1));
    if n == 0 {
        f64::NAN
    } else {
        (s / n as f64).sqrt()
    }
}

fn quantile(mut v: Vec<f64>, q: f64) -> f64 {
    if v.is_empty() {
        return f64::NAN;
    }
    v.sort_by(f64::total_cmp);
    // Nearest-rank.
    let k = ((q * v.len() as f64).ceil() as usize).clamp(1, v.len());
    v[k - 1]
}

/// Run the G8 study.
///
/// # Errors
/// `config.scenario` is not a G8 (static-camera) scenario, or a run fails.
pub fn run_static_camera_study(config: &StaticStudyConfig) -> Result<StaticStudyReport> {
    if config.trials == 0 {
        bail!("the static-camera study needs at least one trial");
    }
    if config
        .joint_bias_mrad
        .is_some_and(|b| !(b.is_finite() && (0.0..=50.0).contains(&b)))
    {
        bail!("joint_bias_mrad must be within [0, 50] mrad");
    }
    let base = ScenarioConfig::preset(config.scenario);
    let sc = base
        .object_follow
        .as_ref()
        .and_then(|s| s.static_camera.as_ref())
        .with_context(|| format!("`{}` is not a static-camera scenario", base.id.slug()))?
        .clone();
    let n_joints = sc.start_joints().len();
    let mut trials = Vec::with_capacity(config.trials);
    for k in 0..config.trials {
        let seed = config.base_seed + k as u64;
        let mut rng = DeterministicRng::new(seed).fork(0x6788);
        let h = config.placement_half_mm;
        let dx = rng.uniform_range(-h, h);
        let dy = rng.uniform_range(-h, h);
        let yaw = rng.uniform_range(0.0, 360.0);
        let mut ext = [[0.0; 3]; 2];
        if config.draw_calibration_error {
            for v in &mut ext[0] {
                *v = rng.normal(0.0, sc.ext_sigma_mm);
            }
            for v in &mut ext[1] {
                *v = rng.normal(0.0, sc.ext_sigma_deg);
            }
        }
        let mut cfg = base.clone();
        if let Some(b) = config.joint_bias_mrad {
            // One bias per joint of the robot the scenario starts (its start joint vector).
            cfg.actuator.joint_bias_rad = (0..n_joints)
                .map(|_| {
                    let sign = if rng.uniform_range(0.0, 1.0) < 0.5 {
                        -1.0
                    } else {
                        1.0
                    };
                    sign * b * 1e-3
                })
                .collect();
        }
        cfg.seed = seed;
        cfg.initial_object_pose = Pose2D::from_mm_deg(sc.aim_mm[0] + dx, sc.aim_mm[1] + dy, yaw);
        if let Some(s) = cfg
            .object_follow
            .as_mut()
            .and_then(|s| s.static_camera.as_mut())
        {
            s.ext_mismatch_mm = ext[0];
            s.ext_mismatch_deg = ext[1];
            if config.no_mask {
                s.mask.predict = false;
            }
        }
        let t0 = Instant::now();
        let out = run_object_follow(&cfg)?;
        let wall_s = t0.elapsed().as_secs_f64();
        let r = out
            .report
            .static_guide
            .context("a static-camera run reports static_guide")?;
        let cold = r.cold_start.unwrap_or_default();
        let cold_err = cold.pos_mm.zip(cold.rot_deg).map(|(a, b)| [a, b]);
        let cold_wrong = !cold.ambiguous
            && cold_err.is_some_and(|[mm, deg]| mm > G8_WRONG_MM || deg > G8_WRONG_DEG);
        trials.push(StaticStudyTrial {
            trial: k,
            seed,
            placement_mm_deg: [dx, dy, yaw],
            ext_error_mm_deg: ext,
            joint_bias_rad: if cfg.actuator.joint_bias_rad.iter().any(|b| *b != 0.0) {
                cfg.actuator.joint_bias_rad.clone()
            } else {
                Vec::new()
            },
            cold_ambiguous: cold.ambiguous,
            cold_error_mm_deg: cold_err,
            cold_wrong,
            object_mm_rot_tilt_yaw: r
                .measured
                .map(|m| [m.pos_mm, m.rot_deg, m.tilt_deg, m.yaw_deg]),
            nees_pos: r.measured.and_then(|m| m.nees_pos),
            nees_pos_filter: r.measured.and_then(|m| m.nees_pos_filter),
            final_tool_mm_deg: [r.final_tool_mm, r.final_tool_deg],
            blind_fraction: r.blind_fraction,
            true_blind_fraction: r.true_blind_fraction,
            hidden_at_end: r.hidden_at_end,
            true_hidden_at_end: r.true_hidden_at_end,
            hidden_fraction_end_pred_true: [
                r.predicted_hidden_fraction_end,
                r.true_hidden_fraction_end,
            ],
            mask_score: r.mask_score,
            wall_s,
            failure_reasons: out.report.failure_reasons.clone(),
        });
    }
    Ok(summarize(
        config,
        [sc.ext_sigma_mm, sc.ext_sigma_deg],
        trials,
    ))
}

fn summarize(
    config: &StaticStudyConfig,
    ext_sigma_mm_deg: [f64; 2],
    trials: Vec<StaticStudyTrial>,
) -> StaticStudyReport {
    let n = trials.len();
    let obj = |i: usize| {
        trials
            .iter()
            .filter_map(move |t| t.object_mm_rot_tilt_yaw.map(|e| e[i]))
    };
    let mean = |v: &[f64]| {
        if v.is_empty() {
            f64::NAN
        } else {
            v.iter().sum::<f64>() / v.len() as f64
        }
    };
    let nees: Vec<f64> = trials.iter().filter_map(|t| t.nees_pos).collect();
    let nees_pos_mean = mean(&nees);
    let nees_filter: Vec<f64> = trials.iter().filter_map(|t| t.nees_pos_filter).collect();
    let tool_mm: Vec<f64> = trials.iter().map(|t| t.final_tool_mm_deg[0]).collect();
    let tool_deg: Vec<f64> = trials.iter().map(|t| t.final_tool_mm_deg[1]).collect();
    let cold_wrong = trials.iter().filter(|t| t.cold_wrong).count();
    let cold_ambiguous = trials.iter().filter(|t| t.cold_ambiguous).count();
    let hidden_at_end = trials.iter().filter(|t| t.true_hidden_at_end).count();
    let predicted_hidden_at_end = trials.iter().filter(|t| t.hidden_at_end).count();
    let within = tool_mm.iter().filter(|&&v| v <= 1.5).count();
    let hci = wilson_interval_95(hidden_at_end, n);
    let wci = wilson_interval_95(within, n);
    let mut r = StaticStudyReport {
        config: config.clone(),
        ext_sigma_mm_deg,
        object_pos_rms_mm: rms(obj(0)),
        object_rot_rms_deg: rms(obj(1)),
        object_tilt_rms_deg: rms(obj(2)),
        object_yaw_rms_deg: rms(obj(3)),
        nees_pos_mean,
        nees_pos_filter_mean: mean(&nees_filter),
        cold_wrong,
        cold_ambiguous,
        cold_wrong_upper_95_pct: (1.0 - wilson_lower_95_one_sided(n - cold_wrong, n)) * 100.0,
        hidden_at_end,
        predicted_hidden_at_end,
        hidden_ci95_pct: [hci[0] * 100.0, hci[1] * 100.0],
        final_tool_rms_mm: rms(tool_mm.iter().copied()),
        final_tool_p95_mm: quantile(tool_mm.clone(), 0.95),
        final_tool_max_mm: tool_mm.iter().copied().fold(0.0, f64::max),
        final_tool_p95_deg: quantile(tool_deg, 0.95),
        final_tool_within: within,
        final_tool_within_ci95_pct: [wci[0] * 100.0, wci[1] * 100.0],
        blind_fraction_mean: trials.iter().map(|t| t.blind_fraction).sum::<f64>() / n as f64,
        true_blind_fraction_mean: trials.iter().map(|t| t.true_blind_fraction).sum::<f64>()
            / n as f64,
        mask_score: trials
            .iter()
            .fold(OcclusionScore::default(), |a, t| a + t.mask_score),
        wall_median_s: quantile(trials.iter().map(|t| t.wall_s).collect(), 0.5),
        gates: Vec::new(),
        trials,
    };
    let measured_all = r.trials.iter().all(|t| t.object_mm_rot_tilt_yaw.is_some());
    r.gates = vec![
        StaticStudyGate {
            name: "object position RMS (last visible frame)".into(),
            threshold: "≤ 1.0 mm".into(),
            measured: format!("{:.3} mm", r.object_pos_rms_mm),
            pass: measured_all && r.object_pos_rms_mm <= 1.0,
        },
        StaticStudyGate {
            name: "object rotation RMS".into(),
            threshold: "≤ 0.5°".into(),
            measured: format!(
                "{:.3}° (tilt {:.3}°, yaw {:.3}°)",
                r.object_rot_rms_deg, r.object_tilt_rms_deg, r.object_yaw_rms_deg
            ),
            pass: measured_all && r.object_rot_rms_deg <= 0.5,
        },
        StaticStudyGate {
            name: "confidently wrong cold starts".into(),
            threshold: "0".into(),
            measured: format!(
                "{}/{n} (one-sided 95 % bound ≤ {:.1} %)",
                r.cold_wrong, r.cold_wrong_upper_95_pct
            ),
            pass: r.cold_wrong == 0,
        },
        StaticStudyGate {
            name: "mean position NEES (3 DoF)".into(),
            threshold: "[1.5, 6]".into(),
            measured: format!("{:.2} (n = {})", r.nees_pos_mean, nees.len()),
            pass: (1.5..=6.0).contains(&r.nees_pos_mean),
        },
        StaticStudyGate {
            name: "part hidden by the robot at the end (truth)".into(),
            threshold: "all trials".into(),
            measured: format!(
                "{}/{n} (tracker's own verdict {}/{n})",
                r.hidden_at_end, r.predicted_hidden_at_end
            ),
            pass: r.hidden_at_end == n,
        },
        StaticStudyGate {
            name: "final tool error, p95 (part hidden)".into(),
            threshold: "≤ 1.5 mm".into(),
            measured: format!(
                "{:.3} mm (RMS {:.3}, max {:.3}; {}/{n} within 1.5 mm)",
                r.final_tool_p95_mm, r.final_tool_rms_mm, r.final_tool_max_mm, r.final_tool_within
            ),
            pass: r.final_tool_p95_mm <= 1.5,
        },
    ];
    r
}

/// Markdown summary of a [`StaticStudyReport`].
#[must_use]
pub fn format_static_study_markdown(r: &StaticStudyReport) -> String {
    let c = &r.config;
    let n = r.trials.len();
    let mut out = format!(
        "G8 study: `{}` | tier B | N={n} (seeds {}..{}) | placement ±{} mm, any yaw | calibration error {} (σ {} mm, {}°){}\n\n",
        c.scenario.slug(),
        c.base_seed,
        c.base_seed + n as u64 - 1,
        c.placement_half_mm,
        if c.draw_calibration_error {
            "drawn"
        } else {
            "off"
        },
        r.ext_sigma_mm_deg[0],
        r.ext_sigma_mm_deg[1],
        c.joint_bias_mrad.map_or_else(String::new, |b| format!(
            " | joint bias ±{b} mrad drawn per trial"
        )),
    );
    if c.no_mask {
        out.push_str("Ablation: occluder prediction off (`mask.predict = false`).\n\n");
    }
    out.push_str("| Gate | Threshold | Measured | Pass |\n|---|---|---|---|\n");
    for g in &r.gates {
        out.push_str(&format!(
            "| {} | {} | {} | {} |\n",
            g.name,
            g.threshold,
            g.measured,
            if g.pass { "pass" } else { "FAIL" }
        ));
    }
    out.push_str(&format!(
        "\nAmbiguous cold starts: {}/{n}. Hidden at end (truth): {}/{n}, 95 % CI [{:.1}, {:.1}] %; by the tracker's verdict {}/{n}. Within 1.5 mm: {}/{n}, 95 % CI [{:.1}, {:.1}] %. Final tool rotation p95 {:.3}°. Mean blind fraction after lock: tracker {:.3}, truth {:.3}. Mean position NEES with the filter covariance alone {:.2}. Median wall time {:.2} s per run.\n",
        r.cold_ambiguous,
        r.hidden_at_end,
        r.hidden_ci95_pct[0],
        r.hidden_ci95_pct[1],
        r.predicted_hidden_at_end,
        r.final_tool_within,
        r.final_tool_within_ci95_pct[0],
        r.final_tool_within_ci95_pct[1],
        r.final_tool_p95_deg,
        r.blind_fraction_mean,
        r.true_blind_fraction_mean,
        r.nees_pos_filter_mean,
        r.wall_median_s,
    ));
    let m = &r.mask_score;
    let pct =
        |v: Option<f64>| v.map_or_else(|| "n/a".to_owned(), |x| format!("{:.1} %", x * 100.0));
    out.push_str(&format!(
        "Mask against truth (tracked captures after lock, pooled): {} samples, {} truly hidden, {} masked; truly hidden samples masked (recall) {}; masked samples truly visible {}; truly hidden samples left unmasked {}.\n",
        m.n_samples,
        m.n_true_hidden,
        m.n_masked,
        pct(m.recall()),
        pct(m.false_mask_fraction()),
        m.n_unmasked_true_hidden(),
    ));
    for t in r.trials.iter().filter(|t| {
        t.cold_wrong
            || !t.true_hidden_at_end
            || t.hidden_at_end != t.true_hidden_at_end
            || t.final_tool_mm_deg[0] > 1.5
    }) {
        out.push_str(&format!(
            "\nnote: trial {} (seed {}) placement [{:.1} mm, {:.1} mm, {:.1}°] cold {:?} wrong {} hidden (truth) {} hidden (tracker) {} tool {:.3} mm / {:.3}°",
            t.trial,
            t.seed,
            t.placement_mm_deg[0],
            t.placement_mm_deg[1],
            t.placement_mm_deg[2],
            t.cold_error_mm_deg,
            t.cold_wrong,
            t.true_hidden_at_end,
            t.hidden_at_end,
            t.final_tool_mm_deg[0],
            t.final_tool_mm_deg[1],
        ));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nearest_rank_quantile_and_rms() {
        assert_eq!(quantile((1..=20).map(f64::from).collect(), 0.95), 19.0);
        assert_eq!(quantile(vec![3.0], 0.5), 3.0);
        assert!((rms([3.0, 4.0].into_iter()) - 12.5_f64.sqrt()).abs() < 1e-12);
    }
}
