//! Independent metric aggregation and side-by-side run comparison.

use serde::{Deserialize, Serialize};
use vg_core::{ControllerStatus, ExperimentLog, RunSummary, StepRecord};

use crate::scenarios::AcceptanceGate;

fn rms(values: &[f64]) -> f64 {
    if values.is_empty() {
        return 0.0;
    }
    let sum_sq: f64 = values.iter().map(|v| v * v).sum();
    (sum_sq / values.len() as f64).sqrt()
}

fn percentile_abs(values: &[f64], p: f64) -> f64 {
    if values.is_empty() {
        return 0.0;
    }
    let mut sorted: Vec<f64> = values.iter().map(|v| v.abs()).collect();
    sorted.sort_by(f64::total_cmp);
    let idx = ((sorted.len() - 1) as f64 * p).round() as usize;
    sorted[idx.min(sorted.len() - 1)]
}

fn max_abs(values: &[f64]) -> f64 {
    values.iter().map(|v| v.abs()).fold(0.0, f64::max)
}

/// Compute independent summary metrics over `steps`.
#[must_use]
pub fn summarize_run(
    steps: &[StepRecord],
    total_wall_time_ms: f64,
    gate: &AcceptanceGate,
) -> RunSummary {
    let total_steps = steps.len();
    let total_sim_time_s = steps.last().map_or(0.0, |s| s.sim_time_s);

    let is_acquisition_run = steps.iter().any(|s| {
        matches!(
            s.command.status,
            ControllerStatus::Searching | ControllerStatus::Approaching
        )
    });
    let lock_idx = if is_acquisition_run {
        steps.iter().position(|s| {
            matches!(
                s.command.status,
                ControllerStatus::Tracking
                    | ControllerStatus::Converged
                    | ControllerStatus::LimitSaturated
                    | ControllerStatus::SingularityGuard
            )
        })
    } else {
        None
    };
    let lock_time_s = lock_idx.map(|i| steps[i].sim_time_s);
    let eval_steps: &[StepRecord] = match lock_idx {
        Some(li) => &steps[li..],
        None => steps,
    };

    let cross_tracks: Vec<f64> = eval_steps.iter().map(|s| s.error.cross_track_mm).collect();
    let yaws: Vec<f64> = eval_steps.iter().map(|s| s.error.yaw_deg).collect();
    let standoffs: Vec<f64> = eval_steps.iter().map(|s| s.error.standoff_mm).collect();

    let cross_track_rms_mm = rms(&cross_tracks);
    let cross_track_p95_mm = percentile_abs(&cross_tracks, 0.95);
    let cross_track_max_mm = max_abs(&cross_tracks);

    let yaw_rms_deg = rms(&yaws);
    let yaw_p95_deg = percentile_abs(&yaws, 0.95);
    let yaw_max_deg = max_abs(&yaws);
    let standoff_rms_mm = rms(&standoffs);

    // Settling time: earliest step from which cross-track stays within 1.0 mm and yaw within 1.0 deg.
    let mut settled_idx: Option<usize> = None;
    for i in (0..total_steps).rev() {
        let e = &steps[i].error;
        if e.cross_track_mm.abs() <= 1.0 && e.yaw_deg.abs() <= 1.0 && e.pose_pos_mm <= 1.0 {
            settled_idx = Some(i);
        } else {
            break;
        }
    }
    let settling_time_s = settled_idx.map(|i| steps[i].sim_time_s);

    // Overshoot: max negative-crossing or post-first-crossing peak of cross_track_mm if sign flips.
    let initial_sign = steps
        .first()
        .map_or(0.0, |s| s.error.cross_track_mm.signum());
    let mut crossed = false;
    let mut overshoot_mm = 0.0_f64;
    for s in steps {
        let ct = s.error.cross_track_mm;
        if initial_sign != 0.0 && ct * initial_sign < 0.0 {
            crossed = true;
        }
        if crossed {
            overshoot_mm = overshoot_mm.max(ct.abs());
        }
    }

    let saturated_count = steps
        .iter()
        .filter(|s| s.actuator_saturated || s.command.status == ControllerStatus::LimitSaturated)
        .count();
    let saturation_fraction = if total_steps > 0 {
        saturated_count as f64 / total_steps as f64
    } else {
        0.0
    };

    let min_manipulability = steps
        .iter()
        .map(|s| s.manipulability)
        .fold(f64::INFINITY, f64::min);
    let min_joint_margin_rad = steps
        .iter()
        .map(|s| s.min_joint_margin_rad)
        .fold(f64::INFINITY, f64::min);

    let usable_latencies: Vec<f64> = steps
        .iter()
        .filter(|s| s.observation.status.is_usable())
        .map(|s| s.observation.age_ms)
        .collect();
    let tracking_coverage_pct = if total_steps > 0 {
        100.0 * usable_latencies.len() as f64 / total_steps as f64
    } else {
        0.0
    };
    let lost_steps = total_steps.saturating_sub(usable_latencies.len());
    let mean_latency_ms = if usable_latencies.is_empty() {
        0.0
    } else {
        usable_latencies.iter().sum::<f64>() / usable_latencies.len() as f64
    };
    let p95_latency_ms = percentile_abs(&usable_latencies, 0.95);

    let final_progress_frac = steps.last().map_or(0.0, |s| s.error.progress_frac);

    let dt_s = if steps.len() >= 2 {
        (steps[1].sim_time_s - steps[0].sim_time_s).max(1e-6)
    } else {
        0.01
    };

    // Joint command jerk RMS across consecutive triplets (rad/s^3).
    let mut jerk_samples = Vec::new();
    for win in steps.windows(3) {
        let qd0 = &win[0].command.joint_vel_rad_s;
        let qd1 = &win[1].command.joint_vel_rad_s;
        let qd2 = &win[2].command.joint_vel_rad_s;
        for ((a, b), c) in qd0.iter().zip(qd1).zip(qd2) {
            let j = (c - 2.0 * b + a) / (dt_s * dt_s);
            jerk_samples.push(j);
        }
    }
    let control_jerk_rms_rad_s3 = rms(&jerk_samples);

    // Planar TCP translational speed regulation error against commanded planar speed (mm/s).
    let mut speed_err_samples = Vec::new();
    for win in steps.windows(2) {
        if win[1].command.status == ControllerStatus::Tracking {
            let p0 = win[0].true_world_se3_tcp.translation.vector;
            let p1 = win[1].true_world_se3_tcp.translation.vector;
            let actual_mm_s = (p1.x - p0.x).hypot(p1.y - p0.y) / dt_s * 1000.0;
            let cmd = &win[0].command.tcp_twist_base;
            let cmd_mm_s = cmd[0].hypot(cmd[1]) * 1000.0;
            speed_err_samples.push(actual_mm_s - cmd_mm_s);
        }
    }
    let along_track_speed_err_rms_mm_s = rms(&speed_err_samples);

    // Observation-loss recovery transitions (Hold -> Tracking with usable observation)
    // and verified/rejected multirate events.
    let mut recovery_count = 0usize;
    let mut recovery_durations = Vec::new();
    let mut loss_started_s: Option<f64> = None;
    let mut false_recovery_count = 0usize;
    for s in steps {
        if let Some(ev) = &s.recovery_event {
            match ev.kind {
                vg_core::RecoveryEventKind::Tier2LocalRecovered
                | vg_core::RecoveryEventKind::Tier3GlobalProposalAccepted => {
                    recovery_count += 1;
                    if let Some(t0) = loss_started_s.take() {
                        recovery_durations.push((s.sim_time_s - t0).max(0.0));
                    }
                    if ev.detail.contains("FALSE_PROPOSAL_ACCEPTED") {
                        false_recovery_count += 1;
                    }
                }
                vg_core::RecoveryEventKind::Tier3GlobalProposalRejected
                | vg_core::RecoveryEventKind::SafeStopLatched
                | vg_core::RecoveryEventKind::SeamLocked
                | vg_core::RecoveryEventKind::OverheadCoarseLocalized
                | vg_core::RecoveryEventKind::CrossSensorCalibrationFault => {}
            }
        }
        if matches!(
            s.command.status,
            ControllerStatus::Searching | ControllerStatus::Approaching
        ) {
            continue;
        }
        let unhealthy =
            s.command.status == ControllerStatus::Hold || !s.observation.status.is_usable();
        if unhealthy && s.command.status != ControllerStatus::Stopped {
            loss_started_s.get_or_insert(s.sim_time_s);
        } else if s.command.status == ControllerStatus::Tracking
            && s.observation.status.is_usable()
            && !s.observation.is_predicted
            && let Some(t0) = loss_started_s.take()
        {
            recovery_count += 1;
            recovery_durations.push((s.sim_time_s - t0).max(0.0));
        }
    }
    let mean_time_to_recovery_s = if recovery_durations.is_empty() {
        None
    } else {
        Some(recovery_durations.iter().sum::<f64>() / recovery_durations.len() as f64)
    };

    let nees_vals: Vec<f64> = steps.iter().filter_map(|s| s.nees).collect();
    let nees_mean = if nees_vals.is_empty() {
        None
    } else {
        Some(nees_vals.iter().sum::<f64>() / nees_vals.len() as f64)
    };
    let cov_samples: Vec<(f64, f64)> = steps
        .iter()
        .filter(|s| s.observation.status.is_usable())
        .filter_map(|s| {
            Some((
                s.observation.perception_lat_err_mm?,
                s.observation.sigma_lat_mm?,
            ))
        })
        .collect();
    let uncertainty_coverage_95_pct = if cov_samples.is_empty() {
        None
    } else {
        let covered = cov_samples
            .iter()
            .filter(|&&(err, sig)| err.abs() <= 1.96 * sig)
            .count();
        Some(100.0 * covered as f64 / cov_samples.len() as f64)
    };

    let residuals: Vec<f64> = steps
        .iter()
        .filter_map(|s| s.cross_sensor_residual_px)
        .collect();
    let cross_sensor_residual_px = if residuals.is_empty() {
        None
    } else {
        Some(residuals.iter().sum::<f64>() / residuals.len() as f64)
    };

    let mut failure_reasons = Vec::new();
    if is_acquisition_run && lock_idx.is_none() && !gate.expect_stopped {
        failure_reasons.push("never locked onto seam (remained in acquisition)".to_owned());
    }
    if let Some(max_ct) = gate.max_cross_track_rms_mm
        && cross_track_rms_mm > max_ct
    {
        failure_reasons.push(format!(
            "cross_track_rms_mm {cross_track_rms_mm:.3} > gate {max_ct:.3}"
        ));
    }
    if let Some(max_pos) = gate.max_final_pos_mm
        && let Some(last) = steps.last()
        && last.error.pose_pos_mm > max_pos
    {
        failure_reasons.push(format!(
            "final pose_pos_mm {:.3} > gate {max_pos:.3}",
            last.error.pose_pos_mm
        ));
    }
    if let Some(max_yaw) = gate.max_yaw_rms_deg
        && yaw_rms_deg > max_yaw
    {
        failure_reasons.push(format!("yaw_rms_deg {yaw_rms_deg:.3} > gate {max_yaw:.3}"));
    }
    if let Some(max_so) = gate.max_standoff_rms_mm
        && standoff_rms_mm > max_so
    {
        failure_reasons.push(format!(
            "standoff_rms_mm {standoff_rms_mm:.3} > gate {max_so:.3}"
        ));
    }
    let saw_stopped = steps
        .iter()
        .any(|s| s.command.status == ControllerStatus::Stopped);
    if gate.expect_stopped && !saw_stopped {
        failure_reasons.push("expected controller to latch Stopped on observation loss".to_owned());
    }
    // Accepting an injected false relocalization proposal is a failure in every scenario;
    // the count is non-zero only when `inject_false_proposals` is set and the gate let one in.
    if false_recovery_count > 0 {
        failure_reasons.push(format!(
            "false_recovery_count {false_recovery_count} > 0 (injected false relocalization proposal accepted)"
        ));
    }

    RunSummary {
        total_steps,
        total_sim_time_s,
        total_wall_time_ms,
        cross_track_rms_mm,
        cross_track_p95_mm,
        cross_track_max_mm,
        yaw_rms_deg,
        yaw_p95_deg,
        yaw_max_deg,
        standoff_rms_mm,
        settling_time_s,
        overshoot_mm,
        saturation_fraction,
        min_manipulability: if min_manipulability.is_finite() {
            min_manipulability
        } else {
            0.0
        },
        min_joint_margin_rad: if min_joint_margin_rad.is_finite() {
            min_joint_margin_rad
        } else {
            0.0
        },
        tracking_coverage_pct,
        lost_steps,
        mean_latency_ms,
        p95_latency_ms,
        final_progress_frac,
        control_jerk_rms_rad_s3,
        along_track_speed_err_rms_mm_s,
        recovery_count,
        mean_time_to_recovery_s,
        false_recovery_count,
        nees_mean,
        uncertainty_coverage_95_pct,
        prior_provenance: None,
        lock_time_s,
        cross_sensor_residual_px,
        success: failure_reasons.is_empty(),
        failure_reasons,
    }
}

/// Side-by-side comparison of two experiment runs (`baseline` vs `candidate`).
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ComparisonReport {
    /// Baseline scenario ID.
    pub baseline_id: String,
    /// Candidate scenario ID.
    pub candidate_id: String,
    /// Cross-track RMS delta (`candidate - baseline`, negative = improvement).
    pub delta_cross_track_rms_mm: f64,
    /// Cross-track max delta (`candidate - baseline`).
    pub delta_cross_track_max_mm: f64,
    /// Yaw RMS delta (`candidate - baseline`).
    pub delta_yaw_rms_deg: f64,
    /// Ratio `baseline.cross_track_rms_mm / candidate.cross_track_rms_mm`.
    pub cross_track_improvement_factor: f64,
}

/// Compare two completed [`ExperimentLog`] runs.
#[must_use]
pub fn compare_logs(baseline: &ExperimentLog, candidate: &ExperimentLog) -> ComparisonReport {
    let base_rms = baseline.summary.cross_track_rms_mm;
    let cand_rms = candidate.summary.cross_track_rms_mm;
    ComparisonReport {
        baseline_id: baseline.scenario_id.clone(),
        candidate_id: candidate.scenario_id.clone(),
        delta_cross_track_rms_mm: cand_rms - base_rms,
        delta_cross_track_max_mm: candidate.summary.cross_track_max_mm
            - baseline.summary.cross_track_max_mm,
        delta_yaw_rms_deg: candidate.summary.yaw_rms_deg - baseline.summary.yaw_rms_deg,
        cross_track_improvement_factor: if cand_rms > 1e-9 {
            base_rms / cand_rms
        } else {
            1.0
        },
    }
}

/// Single point from a seeded parameter sweep.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct SweepPoint {
    /// Parameter name (`"delay_ms"`, `"gain"`, etc.).
    pub param_name: String,
    /// Parameter value.
    pub param_value: f64,
    /// Cross-track RMS error (mm).
    pub cross_track_rms_mm: f64,
    /// Cross-track max error (mm).
    pub cross_track_max_mm: f64,
    /// Yaw RMS error (deg).
    pub yaw_rms_deg: f64,
    /// Whether the scenario's acceptance gate passed.
    pub success: bool,
    /// Host wall execution time (ms).
    pub wall_time_ms: f64,
}
