//! Many draws with several laws under the same conditions.

use std::sync::Mutex;
use std::sync::atomic::{AtomicUsize, Ordering};

use anyhow::{Context, Result, bail};
use serde::{Deserialize, Serialize};
use vg_control::GuidanceLawKind;
use vg_core::FidelityTier;
use vg_core::stats::percentile_nearest_rank;

use super::run_pose_reach_with;
use super::score::PoseReachReport;
use super::spec::{PartPoseBox, PoseTolerance, StartPoseBox};
use crate::frame_sink::{CancelFlag, RunCancelled, RunOptions};
use crate::scenarios::ScenarioConfig;
use crate::wall_clock::WallClock;

/// One law configuration compared in a Monte Carlo batch.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct LawVariant {
    /// Guidance law.
    pub law: GuidanceLawKind,
    /// Target pose filter / delay compensation in the loop.
    pub use_estimator: bool,
}

impl LawVariant {
    /// Every law without the estimator, and every closed-loop law with it.
    #[must_use]
    pub fn all() -> Vec<Self> {
        let mut out = Vec::new();
        for law in GuidanceLawKind::ALL {
            out.push(Self {
                law,
                use_estimator: false,
            });
            if law.supports_estimator() {
                out.push(Self {
                    law,
                    use_estimator: true,
                });
            }
        }
        out
    }

    /// Display label, e.g. `"IBVS + estimator"`.
    #[must_use]
    pub fn label(&self) -> String {
        if self.use_estimator {
            format!("{} + estimator", self.law.label())
        } else {
            self.law.label().to_owned()
        }
    }
}

/// Outcome of one trial of one law variant.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TrialRecord {
    /// Trial index (`0..trials`); the same index means the same conditions for every law.
    pub trial: usize,
    /// Seed of this trial (`base_seed + trial`).
    pub seed: u64,
    /// Guidance law.
    pub law: GuidanceLawKind,
    /// Estimator in the loop.
    pub use_estimator: bool,
    /// Start position offset magnitude (mm).
    pub start_offset_pos_mm: f64,
    /// Start orientation offset magnitude (deg).
    pub start_offset_rot_deg: f64,
    /// True part pose `[x_mm, y_mm, yaw_deg]`.
    pub part_pose_mm_deg: [f64; 3],
    /// Final pose within tolerance.
    pub success: bool,
    /// Final position error (mm).
    pub final_pos_err_mm: f64,
    /// Final orientation error (deg).
    pub final_rot_err_deg: f64,
    /// Time to converge (s), `None` if the run did not converge.
    pub time_to_converge_s: Option<f64>,
    /// Camera path length (mm).
    pub path_length_mm: f64,
    /// Peak camera speed (mm/s).
    pub peak_speed_mm_s: f64,
    /// A model point left the image.
    pub fov_exit: bool,
    /// Frames without a usable measurement.
    pub lost_frames: usize,
    /// Fraction of steps in which any limit of the motion acted, as [`PoseReachMetrics`] counts.
    pub saturation_fraction: f64,
    /// Steps with the singularity guard active.
    pub singularity_guard_steps: usize,
    /// The law latched a safe stop.
    pub stopped: bool,
    /// First failure reason, if any.
    pub failure: Option<String>,
}

/// Median, 95th percentile and maximum of a sample (nearest-rank).
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Quantiles {
    /// Median.
    pub p50: f64,
    /// 95th percentile.
    pub p95: f64,
    /// Maximum.
    pub max: f64,
}

fn quantiles(values: &[f64]) -> Option<Quantiles> {
    if values.is_empty() {
        return None;
    }
    let mut v = values.to_vec();
    v.sort_by(f64::total_cmp);
    Some(Quantiles {
        p50: percentile_nearest_rank(&v, 0.5),
        p95: percentile_nearest_rank(&v, 0.95),
        max: v[v.len() - 1],
    })
}

/// Aggregate of all trials of one law variant.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LawSummary {
    /// Guidance law.
    pub law: GuidanceLawKind,
    /// Estimator in the loop.
    pub use_estimator: bool,
    /// Display label.
    pub label: String,
    /// Number of trials (denominator of every rate).
    pub trials: usize,
    /// Trials whose final pose is within tolerance (numerator of the success rate).
    pub successes: usize,
    /// `successes / trials`.
    pub success_rate: f64,
    /// Final position error over all trials (mm).
    pub final_pos_err_mm: Quantiles,
    /// Final orientation error over all trials (deg).
    pub final_rot_err_deg: Quantiles,
    /// Trials that converged (stayed within tolerance to the end of the run).
    pub converged: usize,
    /// Time to converge over the converged trials (s); `None` when none converged.
    pub time_to_converge_s: Option<Quantiles>,
    /// Trials in which a model point left the image.
    pub fov_exit_trials: usize,
    /// Trials with at least one frame without a usable measurement.
    pub observation_loss_trials: usize,
    /// Trials with at least one step in which a limit of the motion acted.
    pub saturation_trials: usize,
    /// Mean fraction of the steps in which a limit of the motion acted.
    pub mean_saturation_fraction: f64,
    /// Trials in which the singularity guard was active.
    pub singularity_guard_trials: usize,
    /// Trials that ended in a latched safe stop.
    pub stopped_trials: usize,
    /// Mean camera path length (mm).
    pub mean_path_length_mm: f64,
    /// Mean peak camera speed (mm/s).
    pub mean_peak_speed_mm_s: f64,
}

/// Result of [`run_pose_reach_monte_carlo`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MonteCarloReport {
    /// Scenario slug.
    pub scenario: String,
    /// Evidence tier.
    pub fidelity: FidelityTier,
    /// Seed of trial 0; trial `k` uses `base_seed + k`.
    pub base_seed: u64,
    /// Trials per law variant.
    pub trials: usize,
    /// Declared final-pose tolerance.
    pub tolerance: PoseTolerance,
    /// Box of part poses.
    pub part_box: PartPoseBox,
    /// Box of start poses.
    pub start_box: StartPoseBox,
    /// One-line statement of the perturbations in force.
    pub perturbations: String,
    /// One row per law variant, in request order.
    pub summary: Vec<LawSummary>,
    /// Per-trial records, grouped by variant in request order, then by trial.
    pub records: Vec<TrialRecord>,
    /// Simulated duration of one run (s).
    pub sim_duration_s: f64,
    /// Wall-clock time of the whole batch (ms).
    pub wall_time_ms: f64,
}

fn describe_perturbations(cfg: &ScenarioConfig) -> String {
    let m = &cfg.calibration_mismatch;
    let latency = if let Some(p) = cfg.timing.pipeline_latency {
        format!(
            "staged latency {:.0} ms ± {:.0} ms",
            p.stages(0.0).total_delay_s() * 1e3,
            p.inference_jitter_s * 1e3
        )
    } else {
        format!(
            "delay {:.0} ms ± {:.0} ms",
            cfg.timing.delay_s * 1e3,
            cfg.timing.jitter_s * 1e3
        )
    };
    let sensing = if cfg.fidelity() == FidelityTier::SyntheticImage {
        format!("image noise {:.1} DN", cfg.render.noise_std_dn)
    } else {
        format!("pixel noise {:.2} px", cfg.timing.pixel_noise_std_px)
    };
    format!(
        "{sensing}; hand-eye error [{:.1}, {:.1}, {:.1}] mm / {:.1} deg; {latency}; camera {:.0} Hz",
        m.eih_dx_mm, m.eih_dy_mm, m.eih_dz_mm, m.eih_dyaw_deg, cfg.timing.camera_fps
    )
}

fn summarize_variant(variant: LawVariant, records: &[&TrialRecord]) -> LawSummary {
    let n = records.len();
    let nf = n.max(1) as f64;
    let count = |f: &dyn Fn(&TrialRecord) -> bool| records.iter().filter(|r| f(r)).count();
    let successes = count(&|r| r.success);
    let conv: Vec<f64> = records
        .iter()
        .filter_map(|r| r.time_to_converge_s)
        .collect();
    LawSummary {
        law: variant.law,
        use_estimator: variant.use_estimator,
        label: variant.label(),
        trials: n,
        successes,
        success_rate: successes as f64 / nf,
        final_pos_err_mm: quantiles(
            &records
                .iter()
                .map(|r| r.final_pos_err_mm)
                .collect::<Vec<_>>(),
        )
        .unwrap_or_default(),
        final_rot_err_deg: quantiles(
            &records
                .iter()
                .map(|r| r.final_rot_err_deg)
                .collect::<Vec<_>>(),
        )
        .unwrap_or_default(),
        converged: conv.len(),
        time_to_converge_s: quantiles(&conv),
        fov_exit_trials: count(&|r| r.fov_exit),
        observation_loss_trials: count(&|r| r.lost_frames > 0),
        saturation_trials: count(&|r| r.saturation_fraction > 0.0),
        mean_saturation_fraction: records.iter().map(|r| r.saturation_fraction).sum::<f64>() / nf,
        singularity_guard_trials: count(&|r| r.singularity_guard_steps > 0),
        stopped_trials: count(&|r| r.stopped),
        mean_path_length_mm: records.iter().map(|r| r.path_length_mm).sum::<f64>() / nf,
        mean_peak_speed_mm_s: records.iter().map(|r| r.peak_speed_mm_s).sum::<f64>() / nf,
    }
}

fn trial_record(trial: usize, seed: u64, variant: LawVariant, r: &PoseReachReport) -> TrialRecord {
    let m = &r.metrics;
    TrialRecord {
        trial,
        seed,
        law: variant.law,
        use_estimator: variant.use_estimator,
        start_offset_pos_mm: r.draw.start_offset_pos_mm,
        start_offset_rot_deg: r.draw.start_offset_rot_deg,
        part_pose_mm_deg: r.draw.part_pose_mm_deg,
        success: m.success,
        final_pos_err_mm: m.final_pos_err_mm,
        final_rot_err_deg: m.final_rot_err_deg,
        time_to_converge_s: m.time_to_converge_s,
        path_length_mm: m.path_length_mm,
        peak_speed_mm_s: m.peak_speed_mm_s,
        fov_exit: m.fov_exit,
        lost_frames: m.lost_frames,
        saturation_fraction: m.saturation_fraction,
        singularity_guard_steps: m.singularity_guard_steps,
        stopped: m.stopped,
        failure: m.failure_reasons.first().cloned(),
    }
}

/// Seeded Monte Carlo comparison of guidance laws on one pose-reach scenario.
///
/// For each of `trials` seeds (`base_seed + k`) every variant runs on the identical part
/// pose, start pose and noise streams. Runs are distributed over the available CPU cores;
/// each run is self-contained and seeded, so the result does not depend on the thread
/// count or scheduling.
pub fn run_pose_reach_monte_carlo(
    base_cfg: &ScenarioConfig,
    variants: &[LawVariant],
    trials: usize,
    base_seed: u64,
) -> Result<MonteCarloReport> {
    run_pose_reach_monte_carlo_with(
        base_cfg,
        variants,
        trials,
        base_seed,
        &CancelFlag::default(),
    )
}

/// [`run_pose_reach_monte_carlo`] that ends early, with the error [`RunCancelled`], when
/// `cancel` is set.
///
/// # Errors
/// As [`run_pose_reach_monte_carlo`], and [`RunCancelled`].
pub fn run_pose_reach_monte_carlo_with(
    base_cfg: &ScenarioConfig,
    variants: &[LawVariant],
    trials: usize,
    base_seed: u64,
    cancel: &CancelFlag,
) -> Result<MonteCarloReport> {
    let spec = base_cfg
        .pose_reach()
        .context("scenario has no pose-reach specification")?;
    let cell = base_cfg.own_cell()?;
    if variants.is_empty() || trials == 0 {
        bail!("Monte Carlo needs at least one law variant and one trial");
    }
    let start = WallClock::start();
    let jobs: Vec<(usize, LawVariant)> = variants
        .iter()
        .flat_map(|&v| (0..trials).map(move |k| (k, v)))
        .collect();
    let slots: Vec<Mutex<Option<Result<TrialRecord>>>> =
        jobs.iter().map(|_| Mutex::new(None)).collect();
    let next = AtomicUsize::new(0);
    let workers = std::thread::available_parallelism()
        .map_or(1, std::num::NonZero::get)
        .min(jobs.len());

    std::thread::scope(|scope| {
        for _ in 0..workers {
            scope.spawn(|| {
                while !cancel.is_cancelled() {
                    let i = next.fetch_add(1, Ordering::Relaxed);
                    let Some(&(trial, variant)) = jobs.get(i) else {
                        break;
                    };
                    let seed = base_seed.wrapping_add(trial as u64);
                    let mut cfg = base_cfg.clone();
                    cfg.seed = seed;
                    if let Some(pr) = cfg.pose_reach_mut() {
                        pr.law = variant.law;
                        pr.use_estimator = variant.use_estimator;
                    }
                    let mut cancel = cancel.clone();
                    let opts = RunOptions::with_step_sink(&mut cancel);
                    let res = run_pose_reach_with(cell, &cfg, opts)
                        .map(|o| trial_record(trial, seed, variant, &o.report));
                    *slots[i].lock().expect("slot lock") = Some(res);
                }
            });
        }
    });

    if cancel.is_cancelled() {
        return Err(RunCancelled.into());
    }
    let mut records = Vec::with_capacity(jobs.len());
    for slot in slots {
        records.push(
            slot.into_inner()
                .expect("slot lock")
                .context("Monte Carlo worker did not produce a result")??,
        );
    }
    let summary = variants
        .iter()
        .map(|&v| {
            let rows: Vec<&TrialRecord> = records
                .iter()
                .filter(|r| r.law == v.law && r.use_estimator == v.use_estimator)
                .collect();
            summarize_variant(v, &rows)
        })
        .collect();

    Ok(MonteCarloReport {
        scenario: base_cfg.id.slug().to_owned(),
        fidelity: base_cfg.fidelity(),
        base_seed,
        trials,
        tolerance: spec.tolerance,
        part_box: spec.part_box,
        start_box: spec.start_box,
        perturbations: describe_perturbations(base_cfg),
        summary,
        records,
        sim_duration_s: base_cfg.duration_s,
        wall_time_ms: start.elapsed_ms(),
    })
}

/// Format a [`MonteCarloReport`] as a GitHub-flavoured Markdown table.
#[must_use]
pub fn format_monte_carlo_markdown(report: &MonteCarloReport) -> String {
    let mut out = format!(
        "Scenario `{}` — tier {} — base seed {} — N = {} per law — tolerance {} mm / {} deg\nPerturbations: {}\n\n",
        report.scenario,
        report.fidelity.code(),
        report.base_seed,
        report.trials,
        report.tolerance.pos_mm,
        report.tolerance.rot_deg,
        report.perturbations
    );
    out.push_str(
        "| Law | Success | Pos err p50 / p95 (mm) | Rot err p50 / p95 (deg) | Converge p50 / p95 (s) | FOV exit | Obs loss | Sat. steps | Sing. guard | Stopped | Path (mm) | Peak (mm/s) |\n|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n",
    );
    for s in &report.summary {
        let conv = s.time_to_converge_s.map_or_else(
            || "did not converge".to_owned(),
            |q| format!("{:.2} / {:.2}", q.p50, q.p95),
        );
        out.push_str(&format!(
            "| {} | {}/{} ({:.0}%) | {:.3} / {:.3} | {:.3} / {:.3} | {} | {}/{} | {}/{} | {:.1}% | {}/{} | {}/{} | {:.1} | {:.1} |\n",
            s.label,
            s.successes,
            s.trials,
            s.success_rate * 100.0,
            s.final_pos_err_mm.p50,
            s.final_pos_err_mm.p95,
            s.final_rot_err_deg.p50,
            s.final_rot_err_deg.p95,
            conv,
            s.fov_exit_trials,
            s.trials,
            s.observation_loss_trials,
            s.trials,
            s.mean_saturation_fraction * 100.0,
            s.singularity_guard_trials,
            s.trials,
            s.stopped_trials,
            s.trials,
            s.mean_path_length_mm,
            s.mean_peak_speed_mm_s,
        ));
    }
    out.push_str(&format!(
        "\nWall time {:.1} s for {} runs of {:.1} s simulated time each.\n",
        report.wall_time_ms / 1000.0,
        report.records.len(),
        report.sim_duration_s
    ));
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn quantiles_use_nearest_rank() {
        let q = quantiles(&[5.0, 1.0, 3.0, 2.0, 4.0]).unwrap();
        assert_eq!((q.p50, q.p95, q.max), (3.0, 5.0, 5.0));
        assert!(quantiles(&[]).is_none());
    }
}
