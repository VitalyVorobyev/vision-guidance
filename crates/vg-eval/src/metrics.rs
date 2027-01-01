//! Independent metric aggregation and side-by-side run comparison.

use std::collections::HashSet;

use nalgebra::{Isometry3, Vector3};
use serde::{Deserialize, Serialize};
use vg_core::frames::m_to_mm;
use vg_core::{
    ControllerStatus, ExperimentLog, LaserSummaryExt, NeesScale, ObservationStatus,
    RecoveryEventKind, RunSummary, StageWallMs, StepRecord, StereoPitchVerdict, StereoSummaryExt,
    StopCause, TaskError, TimingSummaryExt,
};

use crate::joint_limits::{joint_limit_failure, joint_limits};
use crate::scenarios::{AcceptanceGate, BEFORE_EVENT_S, ScenarioConfig, StopEvent, UnknownStop};

/// Normalized 2-DOF estimation error squared (`0.5 * e^T P^-1 e`) using full 2×2
/// task covariance `[var_lat_mm2, cov_lat_yaw; cov_lat_yaw, var_yaw_deg2]`.
#[must_use]
pub(crate) fn compute_2d_nees(
    err_lat_mm: f64,
    err_yaw_deg: f64,
    cov: &vg_core::TaskCovariance2D,
) -> f64 {
    let a = cov.var_lat_mm2.max(1e-6);
    let b = cov.var_yaw_deg2.max(1e-6);
    let c = cov.cov_lat_yaw;
    let det = a * b - c * c;
    let quad = if det > 1e-12 {
        (b * err_lat_mm * err_lat_mm - 2.0 * c * err_lat_mm * err_yaw_deg
            + a * err_yaw_deg * err_yaw_deg)
            / det
    } else {
        (err_lat_mm * err_lat_mm) / a + (err_yaw_deg * err_yaw_deg) / b
    };
    0.5 * quad
}

/// 95% two-sided Wilson binomial score interval `[low, high]` in `[0.0, 1.0]`.
#[must_use]
pub fn wilson_interval_95(k: usize, n: usize) -> [f64; 2] {
    if n == 0 {
        return [0.0, 1.0];
    }
    let z = 1.959_963_984_540_054_f64;
    let nf = n as f64;
    let p = (k as f64 / nf).clamp(0.0, 1.0);
    let z2 = z * z;
    let denom = 1.0 + z2 / nf;
    let center = (p + z2 / (2.0 * nf)) / denom;
    let half = (z / denom) * ((p * (1.0 - p) / nf) + z2 / (4.0 * nf * nf)).sqrt();
    [
        (center - half).clamp(0.0, 1.0),
        (center + half).clamp(0.0, 1.0),
    ]
}

/// 95% one-sided Wilson binomial lower confidence bound in `[0.0, 1.0]`.
#[must_use]
pub fn wilson_lower_95_one_sided(k: usize, n: usize) -> f64 {
    if n == 0 {
        return 0.0;
    }
    let z = 1.644_853_626_951_472_2_f64;
    let nf = n as f64;
    let p = (k as f64 / nf).clamp(0.0, 1.0);
    let z2 = z * z;
    let denom = 1.0 + z2 / nf;
    let center = (p + z2 / (2.0 * nf)) / denom;
    let half = (z / denom) * ((p * (1.0 - p) / nf) + z2 / (4.0 * nf * nf)).sqrt();
    (center - half).clamp(0.0, 1.0)
}

/// Whether `value` breaks the upper bound `max`. A value that is not a number breaks every
/// bound: `NaN > max` is false, so a plain comparison would let it pass.
#[must_use]
pub(crate) fn exceeds(value: f64, max: f64) -> bool {
    value.is_nan() || value > max
}

/// Fewest control steps from which an error before the loss of the view is judged.
const MIN_SAMPLES_BEFORE_EVENT: usize = 5;

/// Smaller than a control step: keeps a rounded time on its side of a limit (s).
pub(crate) const TIME_EPS_S: f64 = 1e-6;

/// RMS of the values; `None` without a sample.
fn measured_rms(values: &[f64]) -> Option<f64> {
    let sum_sq: f64 = values.iter().map(|v| v * v).sum();
    (!values.is_empty()).then(|| (sum_sq / values.len() as f64).sqrt())
}

fn percentile_abs(values: &[f64], p: f64) -> f64 {
    if values.is_empty() {
        return 0.0;
    }
    let mut sorted: Vec<f64> = values.iter().map(|v| v.abs()).collect();
    sorted.sort_by(f64::total_cmp);
    vg_core::stats::percentile_rounded_index(&sorted, p)
}

fn max_abs(values: &[f64]) -> f64 {
    values.iter().map(|v| v.abs()).fold(0.0, f64::max)
}

/// Compute independent summary metrics over `steps` of a run without a scenario, such as a
/// replay. The time of a stop is not judged.
#[must_use]
pub fn summarize_run(
    steps: &[StepRecord],
    total_wall_time_ms: f64,
    gate: &AcceptanceGate,
) -> RunSummary {
    summarize(steps, total_wall_time_ms, gate, true, None, None)
}

/// [`summarize_run`] of a run of `cfg`, whose stop has to follow the event that causes it.
pub(crate) fn summarize_scenario(
    steps: &[StepRecord],
    total_wall_time_ms: f64,
    cfg: &ScenarioConfig,
) -> RunSummary {
    summarize_contour(steps, total_wall_time_ms, cfg, None)
}

/// [`summarize_scenario`] of a run that brings the tip of a tool to the edge. `link_se3_tip` is
/// where that tip really is in the tool link; `None` for a run that scores the tool link.
pub(crate) fn summarize_contour(
    steps: &[StepRecord],
    total_wall_time_ms: f64,
    cfg: &ScenarioConfig,
    link_se3_tip: Option<&Isometry3<f64>>,
) -> RunSummary {
    summarize(
        steps,
        total_wall_time_ms,
        &cfg.gate,
        cfg.uses_observations(),
        cfg.stop_events(),
        link_se3_tip,
    )
}

/// True place (world, m) of the point that the score is about: the tip of the tool, or the tool
/// link in a run without one.
fn scored_point(step: &StepRecord, link_se3_tip: Option<&Isometry3<f64>>) -> Vector3<f64> {
    let link = &step.true_world_se3_tcp;
    link_se3_tip.map_or(link.translation.vector, |tip| {
        (link * tip).translation.vector
    })
}

/// `observed`: [`ScenarioConfig::uses_observations`]. `events`: [`ScenarioConfig::stop_events`].
/// `link_se3_tip`: as in [`summarize_contour`].
fn summarize(
    steps: &[StepRecord],
    total_wall_time_ms: f64,
    gate: &AcceptanceGate,
    observed: bool,
    events: Option<Result<Vec<StopEvent>, UnknownStop>>,
    link_se3_tip: Option<&Isometry3<f64>>,
) -> RunSummary {
    let (events, no_event) = match events {
        Some(Ok(events)) => (events, None),
        Some(Err(unknown)) => (Vec::new(), Some(unknown)),
        None => (Vec::new(), None),
    };
    let stop = steps
        .iter()
        .find(|s| s.command.status == ControllerStatus::Stopped);
    let event = StopEvent::for_stop(&events, stop.map(|s| s.sim_time_s));
    let unknown = no_event.or_else(|| event?.stop_window_s.err());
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

    let cross_tracks: Vec<f64> = eval_steps
        .iter()
        .filter_map(|s| s.error.cross_track_mm)
        .collect();
    let yaws: Vec<f64> = eval_steps.iter().filter_map(|s| s.error.yaw_deg).collect();
    // A gate with an approach limit judges the height from the first step within the limit.
    let at_height = gate.max_height_approach_frac.map(|_| {
        eval_steps.iter().find(|s| {
            let limit_mm = gate.max_standoff_rms_mm.unwrap_or(f64::INFINITY);
            s.error
                .standoff_mm
                .is_some_and(|mm| !exceeds(mm.abs(), limit_mm))
        })
    });
    let height_from_s = at_height.flatten().map_or(0.0, |s| s.sim_time_s);
    let standoffs: Vec<f64> = eval_steps
        .iter()
        .filter(|s| s.sim_time_s >= height_from_s)
        .filter_map(|s| s.error.standoff_mm)
        .collect();

    let cross_track_rms_mm = measured_rms(&cross_tracks);
    let cross_track_p95_mm = cross_track_rms_mm.map(|_| percentile_abs(&cross_tracks, 0.95));
    let cross_track_max_mm = cross_track_rms_mm.map(|_| max_abs(&cross_tracks));

    let yaw_rms_deg = measured_rms(&yaws);
    let yaw_p95_deg = yaw_rms_deg.map(|_| percentile_abs(&yaws, 0.95));
    let yaw_max_deg = yaw_rms_deg.map(|_| max_abs(&yaws));
    let tilt_rms = |tilt: fn(&TaskError) -> Option<f64>| {
        let tilts: Vec<f64> = eval_steps.iter().filter_map(|s| tilt(&s.error)).collect();
        measured_rms(&tilts)
    };
    let tilt_rms_deg = tilt_rms(TaskError::tilt_deg);
    let tilt_max_deg = eval_steps
        .iter()
        .filter_map(|s| s.error.tilt_deg())
        .reduce(f64::max);
    let tilt_along_rms_deg = tilt_rms(|e| e.tilt_along_deg);
    let tilt_across_rms_deg = tilt_rms(|e| e.tilt_across_deg);
    let standoff_rms_mm = measured_rms(&standoffs);
    let normals: Vec<f64> = eval_steps
        .iter()
        .filter_map(|s| s.laser.normal_err_deg)
        .collect();
    let normal_rms_deg = measured_rms(&normals);

    // Settling time: earliest step from which cross-track stays within 1.0 mm and the
    // orientation (yaw, and the surface normal where it is scored) within 1.0 deg.
    let mut settled_idx: Option<usize> = None;
    for i in (0..total_steps).rev() {
        let e = &steps[i].error;
        let normal_ok = steps[i].laser.normal_err_deg.is_none_or(|a| a <= 1.0);
        if e.cross_track_mm.is_some_and(|ct| ct.abs() <= 1.0)
            && e.yaw_deg.is_none_or(|a| a.abs() <= 1.0)
            && normal_ok
            && e.pose_pos_mm.is_none_or(|d| d <= 1.0)
        {
            settled_idx = Some(i);
        } else {
            break;
        }
    }
    let settling_time_s = settled_idx.map(|i| steps[i].sim_time_s);

    // Overshoot: max negative-crossing or post-first-crossing peak of cross_track_mm if sign flips.
    let initial_sign = steps
        .iter()
        .find_map(|s| s.error.cross_track_mm)
        .map_or(0.0, f64::signum);
    let mut crossed = false;
    let mut overshoot_mm = None;
    for ct in steps.iter().filter_map(|s| s.error.cross_track_mm) {
        if initial_sign != 0.0 && ct * initial_sign < 0.0 {
            crossed = true;
        }
        let peak = overshoot_mm.unwrap_or(0.0);
        overshoot_mm = Some(if crossed { ct.abs().max(peak) } else { peak });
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
        .filter_map(|s| s.min_joint_margin_rad)
        .reduce(f64::min);

    let usable_latencies: Vec<f64> = steps
        .iter()
        .filter(|s| observed && s.observation.status.is_usable())
        .map(|s| s.observation.age_ms)
        .collect();
    let observed = observed && total_steps > 0;
    let tracking_coverage_pct =
        observed.then_some(100.0 * usable_latencies.len() as f64 / total_steps as f64);
    let lost_steps = observed.then(|| total_steps - usable_latencies.len());
    let has_latency = !usable_latencies.is_empty();
    let mean_latency_ms =
        has_latency.then(|| usable_latencies.iter().sum::<f64>() / usable_latencies.len() as f64);
    let p95_latency_ms = has_latency.then(|| percentile_abs(&usable_latencies, 0.95));

    let final_progress_frac = steps.last().and_then(|s| s.error.progress_frac);
    let hold_steps = steps
        .iter()
        .filter(|s| s.command.status == ControllerStatus::Hold)
        .count();
    let hold_fraction = if total_steps > 0 {
        hold_steps as f64 / total_steps as f64
    } else {
        0.0
    };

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
    let control_jerk_rms_rad_s3 = measured_rms(&jerk_samples);

    // Planar TCP translational speed regulation error against commanded planar speed (mm/s).
    let mut speed_err_samples = Vec::new();
    for win in steps.windows(2) {
        if win[1].command.status.is_following() {
            let p0 = win[0].true_world_se3_tcp.translation.vector;
            let p1 = win[1].true_world_se3_tcp.translation.vector;
            let actual_mm_s = (p1.x - p0.x).hypot(p1.y - p0.y) / dt_s * 1000.0;
            let cmd = &win[0].command.tcp_twist_base;
            let cmd_mm_s = cmd[0].hypot(cmd[1]) * 1000.0;
            speed_err_samples.push(actual_mm_s - cmd_mm_s);
        }
    }
    let along_track_speed_err_rms_mm_s = measured_rms(&speed_err_samples);

    // Observation-loss recovery transitions (from an already-tracked state to Hold/lost and
    // back to following with a fresh usable observation) and verified multirate events.
    let mut recovery_count = 0usize;
    let mut recovery_durations = Vec::new();
    let mut loss_started_s: Option<f64> = None;
    let mut has_tracked = false;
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
                    has_tracked = true;
                    if ev.detail.contains("FALSE_PROPOSAL_ACCEPTED") {
                        false_recovery_count += 1;
                    }
                }
                vg_core::RecoveryEventKind::Tier3GlobalProposalRejected
                | vg_core::RecoveryEventKind::SafeStopLatched
                | vg_core::RecoveryEventKind::SeamLocked
                | vg_core::RecoveryEventKind::OverheadCoarseLocalized
                | vg_core::RecoveryEventKind::CrossSensorCalibrationFault
                | vg_core::RecoveryEventKind::StereoPitchFault
                | vg_core::RecoveryEventKind::ImageWithoutPose => {}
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
            if has_tracked {
                loss_started_s.get_or_insert(s.sim_time_s);
            }
        } else if (s.command.status.is_following()
            || s.command.status == ControllerStatus::Converged)
            && s.observation.status.is_usable()
            && !s.observation.is_predicted
        {
            if let Some(t0) = loss_started_s.take() {
                recovery_count += 1;
                recovery_durations.push((s.sim_time_s - t0).max(0.0));
            }
            has_tracked = true;
        }
    }
    let mean_time_to_recovery_s = if recovery_durations.is_empty() {
        None
    } else {
        Some(recovery_durations.iter().sum::<f64>() / recovery_durations.len() as f64)
    };

    // Deduplicate NEES and 95% empirical coverage per distinct camera frame (`seq`), H22.
    let mut seen_seqs: HashSet<u64> = HashSet::new();
    let mut nees_vals = Vec::new();
    let mut lat_cov_samples = Vec::new();
    let mut yaw_cov_samples = Vec::new();
    let mut joint_covered = 0usize;
    let mut joint_total = 0usize;
    let mut uncertainty_frame_count = 0usize;

    for s in steps {
        if !s.observation.status.is_usable() {
            continue;
        }
        let Some(seq) = s.observation.seq else {
            continue;
        };
        if s.nees.is_none()
            && s.observation.perception_lat_err_mm.is_none()
            && s.observation.perception_yaw_err_deg.is_none()
        {
            continue;
        }
        if !seen_seqs.insert(seq) {
            continue;
        }
        uncertainty_frame_count += 1;
        if let Some(n) = s.nees {
            nees_vals.push(n);
            joint_total += 1;
            if s.nees_scale.is_inside_95(n) {
                joint_covered += 1;
            }
        }
        if let (Some(err), Some(sig)) = (
            s.observation.perception_lat_err_mm,
            s.observation.sigma_lat_mm,
        ) {
            lat_cov_samples.push((err, sig));
        }
        if let (Some(err), Some(sig)) = (
            s.observation.perception_yaw_err_deg,
            s.observation.sigma_yaw_deg,
        ) {
            yaw_cov_samples.push((err, sig));
        }
    }

    let nees_mean = if nees_vals.is_empty() {
        None
    } else {
        Some(nees_vals.iter().sum::<f64>() / nees_vals.len() as f64)
    };
    let (uncertainty_coverage_95_pct, uncertainty_coverage_95_ci_pct) =
        if lat_cov_samples.is_empty() {
            (None, None)
        } else {
            let k = lat_cov_samples
                .iter()
                .filter(|&&(err, sig)| err.abs() <= 1.96 * sig)
                .count();
            let n = lat_cov_samples.len();
            let ci = wilson_interval_95(k, n);
            (
                Some(100.0 * k as f64 / n as f64),
                Some([ci[0] * 100.0, ci[1] * 100.0]),
            )
        };
    let (yaw_coverage_95_pct, yaw_coverage_95_ci_pct) = if yaw_cov_samples.is_empty() {
        (None, None)
    } else {
        let k = yaw_cov_samples
            .iter()
            .filter(|&&(err, sig)| err.abs() <= 1.96 * sig)
            .count();
        let n = yaw_cov_samples.len();
        let ci = wilson_interval_95(k, n);
        (
            Some(100.0 * k as f64 / n as f64),
            Some([ci[0] * 100.0, ci[1] * 100.0]),
        )
    };
    let joint_coverage_95_pct = if joint_total == 0 {
        None
    } else {
        Some(100.0 * joint_covered as f64 / joint_total as f64)
    };

    let residuals: Vec<f64> = steps
        .iter()
        .filter_map(|s| s.laser.cross_sensor_residual_px)
        .collect();
    let cross_sensor_residual_px = if residuals.is_empty() {
        None
    } else {
        Some(residuals.iter().sum::<f64>() / residuals.len() as f64)
    };

    let blind = steps
        .iter()
        .filter(|s| s.laser.cross_sensor_unevaluated)
        .count();
    let readings = residuals.len() + blind;
    let cross_sensor_evaluated_frac =
        (readings > 0).then_some(residuals.len() as f64 / readings as f64);

    let mut failure_reasons = Vec::new();
    if steps.is_empty() {
        failure_reasons.push("the run recorded no step".to_owned());
    }
    for (name, v) in [
        ("cross_track_rms_mm", cross_track_rms_mm.unwrap_or(0.0)),
        ("yaw_rms_deg", yaw_rms_deg.unwrap_or(0.0)),
        ("normal_rms_deg", normal_rms_deg.unwrap_or(0.0)),
        ("standoff_rms_mm", standoff_rms_mm.unwrap_or(0.0)),
    ] {
        if !v.is_finite() {
            failure_reasons.push(format!("{name} is not finite"));
        }
    }
    if is_acquisition_run && lock_idx.is_none() && gate.expect_stopped.is_none() {
        failure_reasons.push("never locked onto seam (remained in acquisition)".to_owned());
    }
    let before_event = |error: fn(&TaskError) -> Option<f64>| {
        let start_s = event?.lost_s;
        let window = start_s - BEFORE_EVENT_S - TIME_EPS_S..start_s - TIME_EPS_S;
        let errors: Vec<f64> = steps
            .iter()
            .filter(|s| window.contains(&s.sim_time_s))
            .filter_map(|s| error(&s.error))
            .collect();
        // One or two samples can be right by luck.
        (errors.len() >= MIN_SAMPLES_BEFORE_EVENT)
            .then(|| measured_rms(&errors))
            .flatten()
    };
    let cross_track_before_event_mm = before_event(|e| e.cross_track_mm);
    let yaw_before_event_deg = before_event(|e| e.yaw_deg);
    let stop_travel_mm = event.and(stop).zip(event).map(|(_, event)| {
        let tool = |s: &StepRecord| scored_point(s, link_se3_tip);
        let after = steps.partition_point(|s| s.sim_time_s < event.lost_s - TIME_EPS_S);
        let moved = steps[after..]
            .windows(2)
            .map(|w| (tool(&w[1]) - tool(&w[0])).norm());
        m_to_mm(moved.sum())
    });
    // A run that has to stop, and did so while the approach still had time, has no height to judge.
    let stopped_on_the_way = gate.expect_stopped.is_some()
        && stop.is_some()
        && matches!(at_height, Some(None))
        && matches!(
            (final_progress_frac, gate.max_height_approach_frac),
            (Some(frac), Some(max)) if !exceeds(frac, max)
        );
    let height_limit = |mm: Option<f64>| mm.filter(|_| !stopped_on_the_way);
    let final_pos_mm = steps.last().and_then(|s| s.error.pose_pos_mm);
    let final_standoff_mm = steps.last().and_then(|s| s.error.standoff_mm);
    for (name, value, max) in [
        (
            "cross_track_rms_mm",
            cross_track_rms_mm,
            gate.max_cross_track_rms_mm,
        ),
        ("final pose_pos_mm", final_pos_mm, gate.max_final_pos_mm),
        ("yaw_rms_deg", yaw_rms_deg, gate.max_yaw_rms_deg),
        ("tilt_rms_deg", tilt_rms_deg, gate.max_tilt_rms_deg),
        ("normal_rms_deg", normal_rms_deg, gate.max_normal_rms_deg),
        (
            "standoff_rms_mm",
            standoff_rms_mm,
            height_limit(gate.max_standoff_rms_mm),
        ),
        (
            "final standoff_mm",
            final_standoff_mm.map(f64::abs),
            height_limit(gate.max_final_standoff_mm),
        ),
        (
            "cross_track_before_event_mm",
            cross_track_before_event_mm,
            gate.max_cross_track_before_event_mm
                .filter(|_| no_event.is_none()),
        ),
        (
            "yaw_before_event_deg",
            yaw_before_event_deg,
            gate.max_yaw_before_event_deg.filter(|_| no_event.is_none()),
        ),
        (
            "stop_travel_mm",
            stop_travel_mm,
            // Without a stop there is no way to its end, and the missing stop fails the run.
            stop.and(event)
                .and_then(|e| Some(e.travel?.max_mm(speed_before(steps, &e, link_se3_tip)))),
        ),
    ] {
        match (value, max) {
            (_, None) => {}
            (Some(v), Some(max)) if !exceeds(v, max) => {}
            (Some(v), Some(max)) => failure_reasons.push(format!("{name} {v:.3} > gate {max:.3}")),
            (None, Some(max)) => {
                failure_reasons.push(format!("{name} not measured, gate {max:.3}"));
            }
        }
    }
    if let (Some(at_height), Some(max)) = (at_height, gate.max_height_approach_frac) {
        match at_height.map(|s| s.error.progress_frac) {
            Some(Some(frac)) if !exceeds(frac, max) => {}
            Some(Some(frac)) => failure_reasons.push(format!(
                "height approach took {frac:.3} of the path > gate {max:.3}"
            )),
            Some(None) => failure_reasons.push(format!(
                "height approach not measured along the path, gate {max:.3}"
            )),
            None if stopped_on_the_way => {}
            None => failure_reasons.push("the tool was never at height".to_owned()),
        }
    }
    failure_reasons.extend(stop_failure(stop, gate.expect_stopped, &events, unknown));
    if gate.expect_calibration_fault
        && !steps.iter().any(|s| {
            s.recovery_event.as_ref().is_some_and(|e| {
                matches!(
                    e.kind,
                    RecoveryEventKind::CrossSensorCalibrationFault
                        | RecoveryEventKind::StereoPitchFault
                )
            })
        })
    {
        failure_reasons.push("no watchdog reported a calibration fault".to_owned());
    }
    if let Some(min) = gate.min_progress_frac {
        match final_progress_frac {
            Some(v) if v >= min => {}
            Some(v) => {
                failure_reasons.push(format!("final_progress_frac {v:.3} < gate {min:.3}"));
            }
            None => {
                failure_reasons.push(format!("final_progress_frac not measured, gate {min:.3}"))
            }
        }
    }
    if let Some(min) = gate.min_tracking_coverage_pct {
        match tracking_coverage_pct {
            Some(v) if v >= min => {}
            Some(v) => {
                failure_reasons.push(format!("tracking_coverage_pct {v:.1} < gate {min:.1}"))
            }
            None => {
                failure_reasons.push(format!("tracking_coverage_pct not measured, gate {min:.1}"))
            }
        }
    }
    if let Some(min) = gate.min_watchdog_evaluated_frac
        && cross_sensor_evaluated_frac.is_none_or(|f| f < min)
    {
        failure_reasons.push(format!(
            "watchdog judged {} of {readings} readings, gate {min:.3}",
            residuals.len()
        ));
    }
    // Accepting an injected false relocalization proposal is a failure in every scenario;
    // the count is non-zero only when `inject_false_proposals` is set and the gate let one in.
    if false_recovery_count > 0 {
        failure_reasons.push(format!(
            "false_recovery_count {false_recovery_count} > 0 (injected false relocalization proposal accepted)"
        ));
    }

    // The last reason: it says how the run came to the others.
    let joint_limits = joint_limits(steps, dt_s);
    failure_reasons.extend(joint_limit_failure(joint_limits.as_ref()));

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
        tilt_rms_deg,
        tilt_max_deg,
        tilt_along_rms_deg,
        tilt_across_rms_deg,
        final_tilt_along_deg: steps.last().and_then(|s| s.error.tilt_along_deg),
        final_tilt_across_deg: steps.last().and_then(|s| s.error.tilt_across_deg),
        standoff_rms_mm,
        final_standoff_mm,
        height_approach_mm: at_height.flatten().map(|s| s.error.along_track_mm),
        height_approach_s: at_height.flatten().map(|s| s.sim_time_s),
        cross_track_before_event_mm,
        yaw_before_event_deg,
        stop_travel_mm,
        stop_not_judged: unknown.map(|u| u.why.to_owned()),
        tool_miss_if_goal_from_part_mm: None,
        tool_miss_if_goal_from_part_deg: None,
        settling_time_s,
        overshoot_mm,
        saturation_fraction,
        min_manipulability: if min_manipulability.is_finite() {
            min_manipulability
        } else {
            0.0
        },
        min_joint_margin_rad,
        joint_limits,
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
        nees_scale: steps
            .iter()
            .find(|s| s.nees.is_some())
            .map_or_else(NeesScale::default, |s| s.nees_scale),
        uncertainty_frame_count,
        uncertainty_coverage_95_pct,
        uncertainty_coverage_95_ci_pct,
        yaw_coverage_95_pct,
        yaw_coverage_95_ci_pct,
        joint_coverage_95_pct,
        hold_fraction,
        prior_provenance: None,
        laser: LaserSummaryExt {
            lock_time_s,
            cross_sensor_residual_px,
            cross_sensor_evaluated_frac,
            normal_rms_deg,
        },
        stereo: stereo_summary(steps),
        timing: stage_wall_summary(steps),
        success: failure_reasons.is_empty(),
        failure_reasons,
    }
}

/// Speed of the tool (m/s) when the view of `event` is lost: the highest of the last
/// [`MIN_SAMPLES_BEFORE_EVENT`] control steps before that. Unlimited if no step is before it, and
/// if the robot held for its view in the last [`BEFORE_EVENT_S`]: it may still speed up again. The
/// step of the loss does not count: without delay a correct robot holds in it already.
fn speed_before(
    steps: &[StepRecord],
    event: &StopEvent,
    link_se3_tip: Option<&Isometry3<f64>>,
) -> f64 {
    let lost_s = event.lost_s;
    let n = steps.partition_point(|s| s.sim_time_s < lost_s - TIME_EPS_S);
    if held_for_its_view(&steps[..n], event) {
        return f64::INFINITY;
    }
    let tool = |s: &StepRecord| scored_point(s, link_se3_tip);
    steps[n.saturating_sub(MIN_SAMPLES_BEFORE_EVENT + 1)..n]
        .windows(2)
        .map(|w| (tool(&w[1]) - tool(&w[0])).norm() / (w[1].sim_time_s - w[0].sim_time_s))
        .reduce(f64::max)
        .unwrap_or(f64::INFINITY)
}

/// Whether the robot held in the last [`BEFORE_EVENT_S`] of `before`, the steps before the loss,
/// and its view explains the hold: missing, too old, or good for only a moment. While the delay
/// filter bridges lost frames the robot goes on, so they explain no hold and do not begin the
/// moment after one. A robot that holds for its view already stays on hold until it sees a good frame.
fn held_for_its_view(before: &[StepRecord], event: &StopEvent) -> bool {
    let rule = event.view_explains_hold;
    let mut seen_s = None;
    let mut good_since_s = None;
    let mut on_hold = false;
    before.iter().any(|s| {
        let view = &s.observation;
        let age_s = view.age_ms * 1e-3;
        // A good frame that has become too old is logged as stale, and the filter stops for it.
        let has_frame = view.status.is_usable() || view.status == ObservationStatus::Stale;
        if has_frame {
            seen_s = Some(s.sim_time_s - age_s);
        }
        let bridged = !has_frame
            && !on_hold
            && rule
                .bridges_s
                .zip(seen_s)
                .is_some_and(|(bridges_s, seen_s)| s.sim_time_s - seen_s < bridges_s - TIME_EPS_S);
        if view.status.is_usable() && age_s <= rule.fresh_s + TIME_EPS_S {
            good_since_s.get_or_insert(s.sim_time_s);
        } else if !bridged {
            good_since_s = None;
        }
        let explained = !bridged
            && good_since_s.is_none_or(|t| s.sim_time_s - t <= rule.good_for_s + TIME_EPS_S);
        on_hold = explained && s.command.status == ControllerStatus::Hold;
        on_hold && s.sim_time_s > event.lost_s - BEFORE_EVENT_S
    })
}

/// Why the first stop of a run is not the one that the gate expects.
fn stop_failure(
    stop: Option<&StepRecord>,
    expected: Option<StopCause>,
    events: &[StopEvent],
    unknown: Option<UnknownStop>,
) -> Option<String> {
    let not_before_s = unknown.and_then(|u| u.not_before_s);
    let in_window = |t: f64| {
        (events.is_empty() || events.iter().any(|e| e.contains(t) != Some(false)))
            && not_before_s.is_none_or(|a| t > a - TIME_EPS_S)
    };
    let expected_text = expected.map(|cause| {
        let windows: Vec<String> = events
            .iter()
            .filter_map(|e| e.stop_window_s.ok())
            .map(|[a, b]| format!(" at {a:.2} to {b:.2} s"))
            .collect();
        let when = match not_before_s {
            Some(a) => format!(" not before {a:.2} s"),
            None => windows.join(" or"),
        };
        format!("a stop because of {}{when}", cause.label())
    });
    let Some(s) = stop else {
        return expected_text.map(|e| format!("controller did not stop; expected {e}"));
    };
    if expected.is_some() && s.command.stop_cause == expected && in_window(s.sim_time_s) {
        return None;
    }
    Some(format!(
        "controller stopped unexpectedly at {:.2} s because of {} ({}){}",
        s.sim_time_s,
        s.command
            .stop_cause
            .map_or("no named cause", StopCause::label),
        s.command.reason.as_deref().unwrap_or("no reason given"),
        expected_text.map_or_else(String::new, |e| format!("; expected {e}"))
    ))
}

/// Pitch check of the stereo pair over a run; empty without a pair.
fn stereo_summary(steps: &[StepRecord]) -> StereoSummaryExt {
    let pairs = || {
        steps
            .iter()
            .filter_map(|s| Some((s.sim_time_s, s.stereo.stereo_pitch_check?)))
    };
    let (Some((start_s, _)), Some((end_s, _))) = (pairs().next(), pairs().next_back()) else {
        return StereoSummaryExt::default();
    };
    let checked: Vec<f64> = pairs()
        .filter(|(_, v)| *v != StereoPitchVerdict::NotChecked)
        .map(|(t, _)| t)
        .collect();
    let times: Vec<f64> = std::iter::once(start_s)
        .chain(checked.iter().copied())
        .chain([end_s])
        .collect();
    let unchecked_s = times.windows(2).map(|w| w[1] - w[0]).fold(0.0, f64::max);
    let fault = steps.iter().any(|s| {
        s.recovery_event
            .as_ref()
            .is_some_and(|e| e.kind == RecoveryEventKind::StereoPitchFault)
    });
    let above = pairs()
        .filter(|(_, v)| *v == StereoPitchVerdict::Fault)
        .count();
    let verdict = if fault {
        StereoPitchVerdict::Fault
    } else if above == 0
        && !checked.is_empty()
        && unchecked_s <= StereoSummaryExt::MAX_UNCHECKED_S + 1e-9
    {
        StereoPitchVerdict::InOrder
    } else {
        StereoPitchVerdict::NotChecked
    };
    StereoSummaryExt {
        stereo_pitch_check: Some(verdict),
        stereo_pitch_checked_frac: Some(checked.len() as f64 / pairs().count() as f64),
        stereo_pitch_unchecked_s: Some(unchecked_s),
        stereo_pitch_pairs_above: (above > 0).then_some(above),
    }
}

/// Per-stage p50 / p95 wall time over the steps that ran each stage; empty when no step
/// carries timing (wasm, replayed datasets).
fn stage_wall_summary(steps: &[StepRecord]) -> TimingSummaryExt {
    type Get = fn(&StageWallMs) -> Option<f64>;
    type Set = fn(&mut StageWallMs, f64);
    const FIELDS: [(Get, Set); 6] = [
        (|s| s.render, |s, v| s.render = Some(v)),
        (|s| s.understand, |s, v| s.understand = Some(v)),
        (|s| s.detect, |s, v| s.detect = Some(v)),
        (|s| s.track, |s, v| s.track = Some(v)),
        (|s| s.capture, |s, v| s.capture = Some(v)),
        (|s| s.control, |s, v| s.control = Some(v)),
    ];
    let (mut p50, mut p95) = (StageWallMs::default(), StageWallMs::default());
    for (get, set) in FIELDS {
        let mut v: Vec<f64> = steps
            .iter()
            .filter_map(|s| s.timing.stage_wall_ms.as_ref().and_then(get))
            .collect();
        if v.is_empty() {
            continue;
        }
        v.sort_by(f64::total_cmp);
        set(&mut p50, vg_core::stats::percentile_nearest_rank(&v, 0.5));
        set(&mut p95, vg_core::stats::percentile_nearest_rank(&v, 0.95));
    }
    if p50.is_empty() {
        TimingSummaryExt::default()
    } else {
        TimingSummaryExt {
            stage_wall_p50_ms: Some(p50),
            stage_wall_p95_ms: Some(p95),
        }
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
    /// Absent when one of the runs has no cross-track error, as are the next one and the ratio.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub delta_cross_track_rms_mm: Option<f64>,
    /// Cross-track max delta (`candidate - baseline`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub delta_cross_track_max_mm: Option<f64>,
    /// Yaw RMS delta (`candidate - baseline`), when both runs have a yaw error.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub delta_yaw_rms_deg: Option<f64>,
    /// Ratio `baseline.cross_track_rms_mm / candidate.cross_track_rms_mm`. Also absent if the
    /// candidate has an error of 0.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cross_track_improvement_factor: Option<f64>,
}

/// Compare two completed [`ExperimentLog`] runs.
#[must_use]
pub fn compare_logs(baseline: &ExperimentLog, candidate: &ExperimentLog) -> ComparisonReport {
    let (base, cand) = (&baseline.summary, &candidate.summary);
    let rms = cand.cross_track_rms_mm.zip(base.cross_track_rms_mm);
    let max = cand.cross_track_max_mm.zip(base.cross_track_max_mm);
    ComparisonReport {
        baseline_id: baseline.scenario_id.clone(),
        candidate_id: candidate.scenario_id.clone(),
        delta_cross_track_rms_mm: rms.map(|(cand, base)| cand - base),
        delta_cross_track_max_mm: max.map(|(cand, base)| cand - base),
        delta_yaw_rms_deg: candidate
            .summary
            .yaw_rms_deg
            .zip(baseline.summary.yaw_rms_deg)
            .map(|(cand, base)| cand - base),
        cross_track_improvement_factor: rms
            .filter(|(cand, _)| *cand > 1e-9)
            .map(|(cand, base)| base / cand),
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
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cross_track_rms_mm: Option<f64>,
    /// Cross-track max error (mm).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cross_track_max_mm: Option<f64>,
    /// Yaw RMS error (deg), when the run has one.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub yaw_rms_deg: Option<f64>,
    /// Distance to the goal pose at the last step (mm), for a run that guides to a pose
    /// ([`ScenarioConfig::guides_to_pose`]).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub final_pose_pos_mm: Option<f64>,
    /// Rotation to the goal pose at the last step (deg), like `final_pose_pos_mm`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub final_pose_rot_deg: Option<f64>,
    /// Whether the scenario's acceptance gate passed.
    pub success: bool,
    /// Why not, one text per limit: [`RunSummary::failure_reasons`] of the run.
    #[serde(default)]
    pub failure_reasons: Vec<String>,
    /// See [`RunSummary::stop_not_judged`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stop_not_judged: Option<String>,
    /// Host wall execution time (ms).
    pub wall_time_ms: f64,
}

#[cfg(test)]
mod tests {
    use nalgebra::Isometry3;
    use vg_core::{LaserStepExt, ObservationSummary, RobotCommand, TaskError, TimingStepExt};

    use super::*;

    fn dummy_step(
        step: usize,
        seq: Option<u64>,
        cmd_status: ControllerStatus,
        obs_status: ObservationStatus,
        lat_mm: [f64; 2],
        yaw_deg: [f64; 2],
    ) -> StepRecord {
        let [err_mm, sig_mm] = lat_mm;
        let [err_deg, sig_deg] = yaw_deg;
        let nees = 0.5 * ((err_mm / sig_mm).powi(2) + (err_deg / sig_deg).powi(2));
        StepRecord {
            step,
            sim_time_s: step as f64 * 0.01,
            wall_step_ms: 0.01,
            q: vec![0.0; 6],
            q_dot: vec![0.0; 6],
            true_world_se3_tcp: Isometry3::identity(),
            true_world_se3_cam: Isometry3::identity(),
            true_world_se3_object: Isometry3::identity(),
            assumed_world_se3_tcp: Some(Isometry3::identity()),
            assumed_world_se3_cam: Some(Isometry3::identity()),
            has_ground_truth_poses: true,
            observation: ObservationSummary {
                seq,
                status: obs_status,
                age_ms: 10.0,
                quality: 0.9,
                observed_lateral_mm: Some(0.0),
                sigma_lat_mm: Some(sig_mm),
                sigma_yaw_deg: Some(sig_deg),
                tip_sigma_lat_mm: None,
                tip_sigma_yaw_deg: None,
                perception_lat_err_mm: Some(err_mm),
                perception_yaw_err_deg: Some(err_deg),
                is_predicted: false,
            },
            assumed_calibration_version: "test".to_owned(),
            command: RobotCommand {
                joint_vel_rad_s: vec![0.0; 6],
                tcp_twist_base: [0.0; 6],
                status: cmd_status,
                reason: None,
                stop_cause: (cmd_status == ControllerStatus::Stopped)
                    .then_some(StopCause::ObservationLost),
            },
            actuator_saturated: false,
            manipulability: 0.05,
            min_joint_margin_rad: Some(1.0),
            joint_limits: None,
            error: TaskError {
                cross_track_mm: Some(0.0),
                pose_pos_mm: Some(0.0),
                yaw_deg: Some(0.0),
                ..TaskError::default()
            },
            nees: Some(nees),
            nees_scale: NeesScale::default(),
            recovery_event: None,
            overlay: None,
            laser: LaserStepExt::default(),
            stereo: vg_core::StereoStepExt::default(),
            object_pose: None,
            timing: TimingStepExt::default(),
        }
    }

    #[test]
    fn a_value_without_a_sample_is_absent() {
        let mut step = dummy_step(
            0,
            None,
            ControllerStatus::Hold,
            ObservationStatus::Lost,
            [0.0, 0.3],
            [0.0, 0.5],
        );
        let of = |step: &StepRecord| {
            let steps = [step.clone(), step.clone()];
            summarize_run(&steps, 0.0, &AcceptanceGate::NONE)
        };
        // Never off the path is an overshoot of 0, and a robot that only holds has no speed error.
        let held = of(&step);
        assert_eq!(held.overshoot_mm, Some(0.0));
        assert_eq!(held.along_track_speed_err_rms_mm_s, None);
        assert_eq!(held.min_joint_margin_rad, Some(1.0));
        step.error = TaskError::default();
        step.min_joint_margin_rad = None;
        let unmeasured = of(&step);
        assert_eq!(unmeasured.overshoot_mm, None);
        assert_eq!(unmeasured.min_joint_margin_rad, None);
    }

    #[test]
    fn recovery_count_excludes_startup_and_counts_midrun_recoveries() {
        let steps = vec![
            // Startup steps waiting for first frame should NOT count as a recovery.
            dummy_step(
                0,
                None,
                ControllerStatus::Hold,
                ObservationStatus::Lost,
                [0.0, 0.3],
                [0.0, 0.5],
            ),
            dummy_step(
                1,
                None,
                ControllerStatus::Hold,
                ObservationStatus::Lost,
                [0.0, 0.3],
                [0.0, 0.5],
            ),
            dummy_step(
                2,
                Some(1),
                ControllerStatus::Tracking,
                ObservationStatus::Valid,
                [0.1, 0.3],
                [0.1, 0.5],
            ),
            // Mid-run outage followed by recovery counts as 1.
            dummy_step(
                3,
                Some(1),
                ControllerStatus::Hold,
                ObservationStatus::Stale,
                [0.1, 0.3],
                [0.1, 0.5],
            ),
            dummy_step(
                4,
                Some(2),
                ControllerStatus::Tracking,
                ObservationStatus::Valid,
                [0.1, 0.3],
                [0.1, 0.5],
            ),
        ];
        let summary = summarize_run(&steps, 1.0, &AcceptanceGate::default());
        assert_eq!(summary.recovery_count, 1);
        assert!((summary.hold_fraction - 0.6).abs() < 1e-9);
    }

    /// The same number is inside the region of one scale and outside that of the other.
    #[test]
    fn joint_coverage_uses_the_quantile_of_the_error_dimension() {
        for (scale, inside, outside) in [
            (NeesScale::HalfChi2Dof2, 2.99, 3.01),
            (NeesScale::Chi2Dof6, 12.5, 12.7),
        ] {
            let steps: Vec<StepRecord> = [inside, outside]
                .iter()
                .enumerate()
                .map(|(i, &nees)| {
                    let mut s = dummy_step(
                        i,
                        Some(i as u64),
                        ControllerStatus::Tracking,
                        ObservationStatus::Valid,
                        [0.0, 0.3],
                        [0.0, 0.5],
                    );
                    (s.nees, s.nees_scale) = (Some(nees), scale);
                    s
                })
                .collect();
            let summary = summarize_run(&steps, 1.0, &AcceptanceGate::default());
            assert_eq!(summary.joint_coverage_95_pct, Some(50.0), "{scale:?}");
            assert_eq!(summary.nees_scale, scale);
        }
    }

    /// The height counts from the first step within the limit, and the way there has its own.
    #[test]
    fn the_height_counts_from_the_end_of_the_approach() {
        let gate = AcceptanceGate {
            max_standoff_rms_mm: Some(1.0),
            max_final_standoff_mm: Some(1.0),
            max_height_approach_frac: Some(0.1),
            ..AcceptanceGate::NONE
        };
        // Stand-off error (mm) and progress of each step.
        let run = |steps: &[(f64, f64)]| {
            let steps: Vec<StepRecord> = steps
                .iter()
                .enumerate()
                .map(|(i, &(standoff_mm, frac))| {
                    let mut s = dummy_step(
                        i,
                        Some(i as u64),
                        ControllerStatus::Tracking,
                        ObservationStatus::Valid,
                        [0.0, 0.3],
                        [0.0, 0.5],
                    );
                    s.error.standoff_mm = Some(standoff_mm);
                    s.error.progress_frac = Some(frac);
                    s.error.along_track_mm = 200.0 * frac;
                    s
                })
                .collect();
            summarize_run(&steps, 1.0, &gate)
        };

        let good = run(&[(-10.0, 0.0), (-3.0, 0.05), (-0.6, 0.1), (0.6, 0.3)]);
        assert!(good.success, "{:?}", good.failure_reasons);
        assert!((good.standoff_rms_mm.unwrap() - 0.6).abs() < 1e-12);
        assert_eq!(good.height_approach_mm, Some(20.0));
        assert!(good.height_approach_s.unwrap() > 0.0);

        let reasons = |steps: &[(f64, f64)]| run(steps).failure_reasons.join("; ");
        assert_eq!(
            reasons(&[(-10.0, 0.0), (-0.6, 0.11)]),
            "height approach took 0.110 of the path > gate 0.100"
        );
        // Through the right height and out again.
        assert_eq!(
            reasons(&[(-10.0, 0.0), (0.0, 0.05), (4.0, 0.1), (0.0, 0.2)]),
            "standoff_rms_mm 2.309 > gate 1.000"
        );
        let never = run(&[(-10.0, 0.0), (-9.0, 0.2)]);
        assert!(
            never
                .failure_reasons
                .contains(&"the tool was never at height".to_owned())
        );
        assert_eq!(never.height_approach_mm, None);
    }

    #[test]
    fn an_angle_that_is_not_a_number_fails_a_run_without_limits() {
        let step = || {
            dummy_step(
                0,
                Some(1),
                ControllerStatus::Tracking,
                ObservationStatus::Valid,
                [0.0, 0.3],
                [0.0, 0.5],
            )
        };
        let (mut yaw, mut normal) = (step(), step());
        yaw.error.yaw_deg = Some(f64::NAN);
        normal.laser.normal_err_deg = Some(f64::NAN);
        for (step, name) in [(yaw, "yaw_rms_deg"), (normal, "normal_rms_deg")] {
            let gate = AcceptanceGate {
                max_yaw_rms_deg: None,
                max_tilt_rms_deg: None,
                ..AcceptanceGate::default()
            };
            let summary = summarize_run(&[step], 1.0, &gate);
            assert!(!summary.success);
            assert_eq!(summary.failure_reasons, [format!("{name} is not finite")]);
        }
    }

    #[test]
    fn nees_and_coverage_are_counted_once_per_frame_with_bounds() {
        // 5 steps sharing seq=10 (covered) and 1 step at seq=11 (uncovered) -> 1/2 = 50% coverage, not 5/6.
        let mut steps = Vec::new();
        for s in 0..5 {
            steps.push(dummy_step(
                s,
                Some(10),
                ControllerStatus::Tracking,
                ObservationStatus::Valid,
                [0.2, 0.5],
                [0.2, 1.0],
            ));
        }
        steps.push(dummy_step(
            5,
            Some(11),
            ControllerStatus::Tracking,
            ObservationStatus::Valid,
            [2.0, 0.5],
            [3.0, 1.0],
        ));
        let summary = summarize_run(&steps, 1.0, &AcceptanceGate::default());
        assert_eq!(summary.uncertainty_frame_count, 2);
        assert!((summary.uncertainty_coverage_95_pct.unwrap() - 50.0).abs() < 1e-9);
        assert!((summary.yaw_coverage_95_pct.unwrap() - 50.0).abs() < 1e-9);
        let ci = summary.uncertainty_coverage_95_ci_pct.unwrap();
        assert!(ci[0] < 50.0 && ci[1] > 50.0);
        assert!(summary.joint_coverage_95_pct.is_some());
    }

    fn tracking_steps(n: usize) -> Vec<StepRecord> {
        (0..n)
            .map(|i| {
                dummy_step(
                    i,
                    Some(i as u64),
                    ControllerStatus::Tracking,
                    ObservationStatus::Valid,
                    [0.1, 0.1],
                    [0.1, 0.1],
                )
            })
            .collect()
    }

    #[test]
    fn a_gate_fails_on_a_value_that_was_not_measured() {
        let mut steps = tracking_steps(5);
        for s in &mut steps {
            s.error.yaw_deg = None;
        }
        let gate = AcceptanceGate {
            max_yaw_rms_deg: Some(3.0),
            min_progress_frac: Some(0.0),
            ..AcceptanceGate::NONE
        };
        let summary = summarize_run(&steps, 1.0, &gate);
        assert_eq!(summary.failure_reasons.len(), 2, "{summary:?}");
        assert!(summarize_run(&steps, 1.0, &AcceptanceGate::NONE).success);
    }

    #[test]
    fn a_gate_fails_on_a_value_that_is_not_a_number() {
        let gate = AcceptanceGate::default();
        let mut steps = tracking_steps(5);
        assert!(summarize_run(&steps, 1.0, &gate).success);
        steps[2].error.cross_track_mm = Some(f64::NAN);
        let s = summarize_run(&steps, 1.0, &gate);
        assert!(!s.success, "NaN cross-track must fail: {s:?}");
        assert!(!summarize_run(&[], 1.0, &gate).success, "no step must fail");
    }

    fn stop(step: &mut StepRecord, cause: Option<StopCause>) {
        step.command.status = ControllerStatus::Stopped;
        step.command.stop_cause = cause;
    }

    #[test]
    fn a_run_that_uses_no_observation_has_no_coverage() {
        let steps = tracking_steps(5);
        let mut cfg = ScenarioConfig::preset(crate::ScenarioId::E0LineFollowDisturbance);
        cfg.gate = AcceptanceGate {
            min_tracking_coverage_pct: Some(50.0),
            ..AcceptanceGate::NONE
        };
        let closed = summarize_scenario(&steps, 1.0, &cfg);
        assert_eq!(closed.tracking_coverage_pct, Some(100.0));
        assert_eq!(closed.lost_steps, Some(0));
        assert!(closed.success, "{:?}", closed.failure_reasons);

        cfg.planar_mut().unwrap().controller = crate::ControllerMode::OpenLoopBaseline;
        let open = summarize_scenario(&steps, 1.0, &cfg);
        assert_eq!((open.tracking_coverage_pct, open.lost_steps), (None, None));
        assert_eq!((open.mean_latency_ms, open.p95_latency_ms), (None, None));
        let why = "tracking_coverage_pct not measured, gate 50.0";
        assert_eq!(open.failure_reasons, [why]);
    }

    #[test]
    fn an_unexpected_stop_fails_and_an_expected_one_passes() {
        let mut steps = tracking_steps(5);
        stop(&mut steps[4], Some(StopCause::ObservationLost));
        assert!(!summarize_run(&steps, 1.0, &AcceptanceGate::NONE).success);
        let expect = AcceptanceGate {
            expect_stopped: Some(StopCause::ObservationLost),
            ..AcceptanceGate::NONE
        };
        assert!(summarize_run(&steps, 1.0, &expect).success);
        steps[4].command.status = ControllerStatus::Tracking;
        assert!(!summarize_run(&steps, 1.0, &expect).success, "did not stop");
    }

    /// Both the stop that came and the expected one are named, also when a stop has no cause or a
    /// cause that no preset expects.
    #[test]
    fn a_stop_for_another_reason_fails() {
        let gate = AcceptanceGate {
            expect_stopped: Some(StopCause::ObservationLost),
            ..AcceptanceGate::NONE
        };
        for (cause, named) in [
            (Some(StopCause::CalibrationFault), "calibration fault"),
            (Some(StopCause::ClockFault), "clock fault"),
            (Some(StopCause::RobotStateLost), "lost robot states"),
            (Some(StopCause::AcquisitionTimeout), "not found"),
            (Some(StopCause::NoPath), "missing path"),
            (None, "no named cause"),
        ] {
            let mut steps = tracking_steps(5);
            stop(&mut steps[4], cause);
            let s = summarize_run(&steps, 1.0, &gate);
            let [reason] = &s.failure_reasons[..] else {
                panic!("{cause:?}: {:?}", s.failure_reasons)
            };
            assert!(reason.contains(named), "{reason}");
            assert!(reason.contains("expected a stop because of lost observations"));
        }
    }

    /// A run of 2 s that loses the view at 0.8 s, `cross_track_mm(t)` beside its path, and stops
    /// at `stop_s`. The tool moves at the commanded 40 mm/s until 0.84 s.
    fn run_with_event(stop_s: f64, cross_track_mm: fn(f64) -> f64) -> RunSummary {
        run_that_moves_until(0.04, 0.84, stop_s, cross_track_mm)
    }

    fn run_that_moves_until(
        speed_m_s: f64,
        still_s: f64,
        stop_s: f64,
        cross_track_mm: fn(f64) -> f64,
    ) -> RunSummary {
        let cfg = ScenarioConfig::preset(crate::ScenarioId::E4OcclusionHoldStop);
        assert_eq!(cfg.stop_events().unwrap().unwrap()[0].lost_s, 0.8);
        let mut steps = tracking_steps(200);
        for (i, s) in steps.iter_mut().enumerate() {
            let t = i as f64 * 0.01;
            s.sim_time_s = t;
            s.true_world_se3_tcp.translation.vector.x = speed_m_s * t.min(still_s);
            s.error.cross_track_mm = Some(cross_track_mm(t));
            (s.error.tilt_along_deg, s.error.tilt_across_deg) = (Some(0.0), Some(0.0));
            s.error.progress_frac = Some(0.05);
            if t >= stop_s - 1e-9 {
                stop(s, Some(StopCause::ObservationLost));
            }
        }
        summarize_scenario(&steps, 1.0, &cfg)
    }

    /// The first covered image is taken at 0.80 s and arrives 15 ms later, so the monitor counts
    /// its 0.50 s from the step at 0.82 s. A monitor with a dropout limit of 0.55 s is too late.
    #[test]
    fn a_stop_has_to_follow_the_event_in_time() {
        for (stop_s, passes) in [
            (0.79, false),
            (1.30, false),
            (1.31, true),
            (1.32, true),
            (1.33, true),
            (1.34, false),
            (1.37, false),
            (1.52, false),
        ] {
            let s = run_with_event(stop_s, |_| 0.0);
            assert_eq!(s.success, passes, "{stop_s}: {:?}", s.failure_reasons);
            if !passes {
                let reason = &s.failure_reasons[0];
                assert!(reason.contains(&format!("at {stop_s:.2} s")), "{reason}");
                assert!(reason.contains("at 1.31 to 1.33 s"), "{reason}");
            }
        }
    }

    /// The path is judged over the last 0.3 s before the event, not earlier and not later.
    #[test]
    fn the_path_before_the_event_has_to_be_right() {
        let error = |f: fn(f64) -> f64| {
            let s = run_with_event(1.32, f);
            (s.cross_track_before_event_mm.unwrap(), s.success)
        };
        assert_eq!(error(|t| if t < 0.495 { 9.0 } else { 0.5 }), (0.5, true));
        assert_eq!(error(|t| if t < 0.795 { 0.5 } else { 9.0 }), (0.5, true));
        let (rms, passes) = error(|t| if t < 0.645 { 0.0 } else { 2.0 });
        assert!((rms - 2.0_f64.sqrt()).abs() < 1e-9 && !passes, "{rms}");
        let s = run_with_event(1.32, |_| 2.0);
        assert!(s.failure_reasons[0].contains("cross_track_before_event_mm 2.000 > gate 1.000"));
    }

    #[test]
    fn the_way_after_the_event_is_measured_until_standstill() {
        let travel = run_with_event(1.32, |_| 0.0).stop_travel_mm.unwrap();
        assert!((travel - 1.6).abs() < 1e-9, "{travel}");
        assert_eq!(run_with_event(9.0, |_| 0.0).stop_travel_mm, None);
        let no_event = summarize_run(&tracking_steps(5), 1.0, &AcceptanceGate::NONE);
        assert_eq!(no_event.stop_travel_mm, None);
        assert_eq!(no_event.cross_track_before_event_mm, None);
    }

    /// The robot learns of the loss after 0.02 s, brakes from the next step on and needs at most
    /// 0.89 mm for it: 2.09 mm at 40 mm/s. One that reacts later fails, even though it stops in
    /// time and for the right reason.
    #[test]
    fn a_tool_that_keeps_moving_without_a_view_fails() {
        for (still_s, travel_mm, passes) in [
            (0.8, 0.0, true),
            (0.85, 2.0, true),
            (0.86, 2.4, false),
            (1.0, 8.0, false),
            (1.32, 20.8, false),
        ] {
            let s = run_that_moves_until(0.04, still_s, 1.32, |_| 0.0);
            let travel = s.stop_travel_mm.unwrap();
            assert!((travel - travel_mm).abs() < 1e-9, "{still_s} s: {travel}");
            assert_eq!(s.success, passes, "{still_s} s: {:?}", s.failure_reasons);
            if !passes {
                let expected = format!("stop_travel_mm {travel_mm:.3} > gate 2.089");
                assert_eq!(s.failure_reasons, [expected]);
            }
        }
    }

    /// A tool that is slower than commanded has less way. At 26.3 mm/s one image period more, 0.04 s,
    /// is too late.
    #[test]
    fn a_slow_tool_has_a_shorter_way() {
        for (still_s, passes) in [(0.83, true), (0.86, false)] {
            let s = run_that_moves_until(0.0263, still_s, 1.32, |_| 0.0);
            assert_eq!(s.success, passes, "{still_s} s: {:?}", s.failure_reasons);
            if !passes {
                assert_eq!(s.failure_reasons, ["stop_travel_mm 1.578 > gate 1.173"]);
            }
        }
    }

    /// The tool moves at 26.3 mm/s and goes on after the loss for a way between the limit for this
    /// speed and the one for the commanded speed. That is too far, unless the speed at the loss is
    /// unknown because the robot held for its view shortly before. A hold for another reason, one
    /// needless step or a singular joint system, does not raise the limit.
    #[test]
    fn only_a_hold_for_the_view_raises_the_limit() {
        const SPEED_M_S: f64 = 0.0263;
        type Bad = fn(&mut StepRecord);
        // The view is bad and the robot holds from the first to the second time (s).
        let passes = |filter: bool, bad: Bad, bad_s: [f64; 2], hold_s: [f64; 2]| {
            let mut cfg = ScenarioConfig::preset(crate::ScenarioId::E4OcclusionHoldStop);
            cfg.planar_mut().unwrap().contour.use_delay_filter = filter;
            let event = cfg.stop_events().unwrap().unwrap()[0];
            assert!((event.lost_s - 0.8).abs() < 1e-9);
            let stop_s = event.stop_window_s.unwrap()[1];
            let limit_mm = event.travel.unwrap().max_mm(SPEED_M_S);
            let way_mm = 0.5 * (limit_mm + event.travel.unwrap().max_mm(f64::INFINITY));
            let mut steps = tracking_steps(200);
            for (i, s) in steps.iter_mut().enumerate() {
                let t = i as f64 * 0.01;
                let within = |[a, b]: [f64; 2]| t > a - 1e-9 && t < b - 1e-9;
                s.sim_time_s = t;
                s.true_world_se3_tcp.translation.vector.x =
                    SPEED_M_S * t.min(0.8 + 1e-3 * way_mm / SPEED_M_S);
                (s.error.tilt_along_deg, s.error.tilt_across_deg) = (Some(0.0), Some(0.0));
                s.error.progress_frac = Some(0.05);
                if within(bad_s) {
                    bad(s);
                }
                if within(hold_s) {
                    s.command.status = ControllerStatus::Hold;
                }
                if t > stop_s - 1e-9 {
                    stop(s, Some(StopCause::ObservationLost));
                }
            }
            let reasons = summarize_scenario(&steps, 1.0, &cfg).failure_reasons;
            let too_far = format!("stop_travel_mm {way_mm:.3} > gate {limit_mm:.3}");
            assert!(reasons.is_empty() || reasons == [too_far], "{reasons:?}");
            reasons.is_empty()
        };
        let lost: Bad = |s| s.observation.status = ObservationStatus::Lost;
        let aged: Bad = |s| {
            s.observation.status = ObservationStatus::Stale;
            s.observation.age_ms = 260.0;
        };
        let old: Bad = |s| s.observation.age_ms = 240.0;
        for (what, filter, bad, bad_s, hold_s, raised) in [
            ("no hold", false, lost, [0.6, 0.6], [0.6, 0.6], false),
            ("needless step", false, lost, [0.6, 0.6], [0.6, 0.61], false),
            (
                "singular joints",
                false,
                lost,
                [0.6, 0.6],
                [0.6, 0.7],
                false,
            ),
            ("missing", false, lost, [0.6, 0.61], [0.6, 0.61], true),
            ("too old", false, aged, [0.6, 0.61], [0.6, 0.61], true),
            ("still old", false, old, [0.6, 0.61], [0.6, 0.61], true),
            ("shortest hold", false, lost, [0.6, 0.61], [0.6, 0.64], true),
            // Only the rest of the hold is in the last 0.3 s, and the view is good there.
            ("its rest", false, lost, [0.47, 0.49], [0.47, 0.52], true),
            ("long after", false, lost, [0.47, 0.49], [0.55, 0.56], false),
            // The filter bridges a lost frame for 0.25 s and does not hold for it.
            ("bridged", true, lost, [0.54, 0.56], [0.55, 0.56], false),
            ("after it", true, lost, [0.54, 0.56], [0.58, 0.59], false),
            ("bridged long", true, lost, [0.5, 0.79], [0.7, 0.72], false),
            ("given up", true, lost, [0.5, 0.79], [0.74, 0.78], true),
            ("seen again", true, lost, [0.4, 0.7], [0.7, 0.72], true),
            ("no view yet", true, lost, [0.0, 0.56], [0.0, 0.56], true),
            (
                "filter, too old",
                true,
                aged,
                [0.6, 0.61],
                [0.6, 0.61],
                true,
            ),
        ] {
            assert_eq!(passes(filter, bad, bad_s, hold_s), raised, "{what}");
        }
    }

    /// The same with the log of a run that loses one frame at 0.56 s: a hold after it is explained
    /// without the delay filter and needless with it.
    #[test]
    fn a_lost_frame_that_the_filter_bridged_explains_no_hold_in_a_run() {
        for filter in [false, true] {
            let mut cfg = ScenarioConfig::preset(crate::ScenarioId::E0LostObservationStop);
            cfg.planar_mut().unwrap().contour.use_delay_filter = filter;
            cfg.timing.dropout_windows.insert(0, (0.54, 0.57));
            let event = cfg.stop_events().unwrap().unwrap()[0];
            assert!((event.lost_s - 0.8).abs() < 1e-9);
            let mut steps = crate::run_scenario(&cfg).unwrap().steps;
            let lost = steps
                .iter()
                .position(|s| s.observation.status == ObservationStatus::Lost && s.sim_time_s > 0.5)
                .unwrap();
            assert!(steps[lost].sim_time_s < 0.6);
            assert_eq!(steps[lost].observation.is_predicted, filter);
            steps[lost].command.status = ControllerStatus::Hold;
            assert_eq!(speed_before(&steps, &event, None).is_finite(), filter);
        }
    }

    /// The robot holds because its frame is too old. A lost frame arrives, which the filter would
    /// bridge for a robot in motion, and the hold goes on. The view explains it to its end, also
    /// when only the lost frame is in the 0.3 s before the loss that has to stop the robot. A hold
    /// that begins during the lost frame is not explained.
    #[test]
    fn a_lost_frame_after_an_old_one_explains_the_rest_of_the_hold() {
        let mut cfg = ScenarioConfig::preset(crate::ScenarioId::E0LostObservationStop);
        cfg.planar_mut().unwrap().contour.use_delay_filter = true;
        cfg.planar_mut().unwrap().contour.delay_filter.max_predict_s = 1.0;
        let event = cfg.stop_events().unwrap().unwrap()[0];
        assert!((event.lost_s - 0.8).abs() < 1e-9);
        for (hold_from_s, explained) in [(0.46, true), (0.52, false)] {
            let mut steps = tracking_steps(80);
            for (i, s) in steps.iter_mut().enumerate() {
                let t = i as f64 * 0.01;
                s.sim_time_s = t;
                s.observation.age_ms = 20.0;
                // The last good frame is from 0.2 s, too old from 0.46 s on, and lost from 0.5 s.
                if (0.455..0.495).contains(&t) {
                    s.observation.status = ObservationStatus::Stale;
                    s.observation.age_ms = (t - 0.2) * 1e3;
                } else if (0.495..0.555).contains(&t) {
                    s.observation.status = ObservationStatus::Lost;
                }
                if t > hold_from_s - 1e-6 && t < 0.555 {
                    s.command.status = ControllerStatus::Hold;
                }
            }
            assert_eq!(
                held_for_its_view(&steps, &event),
                explained,
                "{hold_from_s}"
            );
        }
    }

    /// Without delay the robot holds in the step in which the view is lost. That hold does not raise
    /// the limit to the commanded speed.
    #[test]
    fn the_hold_for_the_loss_itself_does_not_raise_the_limit() {
        let mut cfg = ScenarioConfig::preset(crate::ScenarioId::E4OcclusionHoldStop);
        cfg.timing.delay_s = 0.0;
        let mut steps = tracking_steps(200);
        for (i, s) in steps.iter_mut().enumerate() {
            s.sim_time_s = i as f64 * 0.01;
            s.true_world_se3_tcp.translation.vector.x = 0.0263 * s.sim_time_s.min(0.84);
            if s.sim_time_s > 0.8 - 1e-9 {
                s.command.status = ControllerStatus::Hold;
            }
            if s.sim_time_s > 1.3 - 1e-9 {
                stop(s, Some(StopCause::ObservationLost));
            }
        }
        let reasons = summarize_scenario(&steps, 1.0, &cfg).failure_reasons;
        let travel = "stop_travel_mm 1.052 > gate 0.647";
        assert!(reasons.iter().any(|r| r == travel), "{reasons:?}");
    }

    /// An error is judged from five steps on.
    #[test]
    fn a_path_of_a_few_steps_before_the_event_is_not_measured() {
        let cfg = ScenarioConfig::preset(crate::ScenarioId::E4OcclusionHoldStop);
        let mut steps = tracking_steps(200);
        for (i, s) in steps.iter_mut().enumerate() {
            s.sim_time_s = 0.8 + (i as f64 - 4.0) * 0.01;
        }
        let measured = |steps: &[StepRecord]| {
            let s = summarize_scenario(steps, 1.0, &cfg);
            assert!(!s.success);
            s.cross_track_before_event_mm.is_some()
        };
        assert!(!measured(&steps));
        steps.insert(0, steps[0].clone());
        steps[0].sim_time_s = 0.75;
        assert!(measured(&steps));
    }

    /// A tool that leans to both sides by 2.4° leans by 3.4°, which one limit judges.
    #[test]
    fn a_tool_that_leans_fails_its_own_limit() {
        let mut steps = tracking_steps(100);
        let gate = AcceptanceGate {
            max_yaw_rms_deg: Some(3.0),
            max_tilt_rms_deg: Some(3.0),
            ..AcceptanceGate::NONE
        };
        let unknown = summarize_run(&steps, 1.0, &gate);
        assert_eq!(
            unknown.failure_reasons,
            ["tilt_rms_deg not measured, gate 3.000"]
        );
        for (across_deg, passes) in [(1.0, true), (-2.4, false)] {
            for s in &mut steps {
                s.error.tilt_along_deg = Some(2.4);
                s.error.tilt_across_deg = Some(across_deg);
            }
            let s = summarize_run(&steps, 1.0, &gate);
            assert_eq!(s.success, passes, "{:?}", s.failure_reasons);
            assert!((s.tilt_along_rms_deg.unwrap() - 2.4).abs() < 1e-9);
            assert_eq!(s.final_tilt_across_deg, Some(across_deg));
            if !passes {
                assert_eq!(s.failure_reasons, ["tilt_rms_deg 3.392 > gate 3.000"]);
                assert!((s.tilt_max_deg.unwrap() - 3.392).abs() < 1e-3);
            }
        }
    }

    /// A run that has to stop is not judged by a height that it had no time to reach. Every other
    /// run that is never at height fails.
    #[test]
    fn a_stop_on_the_way_to_the_height_passes_only_if_it_was_asked_for() {
        let run = |expect_stopped: bool, stops: bool, standoff_mm: f64, progress: f64| {
            let gate = AcceptanceGate {
                max_standoff_rms_mm: Some(1.0),
                max_final_standoff_mm: Some(1.0),
                max_height_approach_frac: Some(0.1),
                expect_stopped: expect_stopped.then_some(StopCause::ObservationLost),
                ..AcceptanceGate::NONE
            };
            let mut steps = tracking_steps(5);
            for s in &mut steps {
                s.error.standoff_mm = Some(-10.0);
                s.error.progress_frac = Some(progress);
            }
            steps[3].error.standoff_mm = Some(standoff_mm);
            if stops {
                stop(&mut steps[4], Some(StopCause::ObservationLost));
            }
            summarize_run(&steps, 1.0, &gate)
        };
        let on_the_way = run(true, true, -5.0, 0.05);
        assert!(on_the_way.success, "{:?}", on_the_way.failure_reasons);
        assert_eq!(on_the_way.height_approach_s, None);
        for (what, s) in [
            ("not asked to stop", run(false, true, -5.0, 0.05)),
            ("did not stop", run(true, false, -5.0, 0.05)),
            ("had the time", run(true, true, -5.0, 0.2)),
            ("was at height and left it", run(true, true, 0.0, 0.05)),
        ] {
            assert!(!s.success, "{what}");
            let height = |r: &String| r.contains("standoff_mm") || r.contains("height");
            assert!(
                s.failure_reasons.iter().any(height),
                "{what}: {:?}",
                s.failure_reasons
            );
        }
    }

    #[test]
    fn standing_still_fails_a_progress_gate() {
        let gate = AcceptanceGate {
            min_progress_frac: Some(0.2),
            ..AcceptanceGate::default()
        };
        let mut steps = tracking_steps(5);
        for s in &mut steps {
            s.error.progress_frac = Some(0.0);
        }
        assert!(!summarize_run(&steps, 1.0, &gate).success);
        steps[4].error.progress_frac = Some(0.25);
        assert!(summarize_run(&steps, 1.0, &gate).success);
    }

    #[test]
    fn a_clamped_step_counts_as_following() {
        // The TCP moves at 100 mm/s where 80 mm/s is commanded; one outage at steps 4 and 5.
        let run = |moving: ControllerStatus| {
            let steps: Vec<StepRecord> = (0..10)
                .map(|i| {
                    let lost = i == 4 || i == 5;
                    let (cmd, obs) = if lost {
                        (ControllerStatus::Hold, ObservationStatus::Lost)
                    } else {
                        (moving, ObservationStatus::Valid)
                    };
                    let mut s = dummy_step(i, Some(i as u64), cmd, obs, [0.1, 0.3], [0.1, 0.5]);
                    s.true_world_se3_tcp = Isometry3::translation(0.001 * i as f64, 0.0, 0.0);
                    s.command.tcp_twist_base[0] = 0.08;
                    s
                })
                .collect();
            summarize_run(&steps, 1.0, &AcceptanceGate::default())
        };
        let (free, clamped) = (
            run(ControllerStatus::Tracking),
            run(ControllerStatus::LimitSaturated),
        );
        assert!((free.along_track_speed_err_rms_mm_s.unwrap() - 20.0).abs() < 1e-9);
        assert!((clamped.along_track_speed_err_rms_mm_s.unwrap() - 20.0).abs() < 1e-9);
        assert_eq!((free.recovery_count, clamped.recovery_count), (1, 1));
        // Only this one asks whether the command was limited.
        assert!(free.saturation_fraction == 0.0 && clamped.saturation_fraction > 0.5);
    }

    #[test]
    fn a_watchdog_that_judges_too_little_fails_its_gate() {
        let run = |judged: usize, blind: usize| {
            let steps: Vec<StepRecord> = (0..judged + blind)
                .map(|i| {
                    let mut s = dummy_step(
                        i,
                        Some(i as u64),
                        ControllerStatus::Tracking,
                        ObservationStatus::Valid,
                        [0.1, 0.3],
                        [0.1, 0.5],
                    );
                    if i < judged {
                        s.laser.cross_sensor_residual_px = Some(0.4);
                    } else {
                        s.laser.cross_sensor_unevaluated = true;
                    }
                    s
                })
                .collect();
            let gate = AcceptanceGate {
                min_watchdog_evaluated_frac: Some(0.9),
                ..AcceptanceGate::NONE
            };
            let s = summarize_run(&steps, 1.0, &gate);
            (s.laser.cross_sensor_evaluated_frac, s.success)
        };
        assert_eq!(run(9, 1), (Some(0.9), true));
        assert_eq!(run(8, 2), (Some(0.8), false));
        assert_eq!(run(0, 10), (Some(0.0), false));
        // Without a single reading there is nothing to pass on.
        assert_eq!(run(0, 0), (None, false));
    }

    /// A run counts as checked only if no more than 0.5 s passed without a judgement, at the
    /// start and the end too. Steps are 10 ms apart.
    #[test]
    fn a_stereo_run_with_a_long_unchecked_time_is_not_in_order() {
        use StereoPitchVerdict::{Fault, InOrder, NotChecked};
        let run = |verdicts: Vec<Option<StereoPitchVerdict>>| {
            let steps: Vec<StepRecord> = verdicts
                .into_iter()
                .enumerate()
                .map(|(i, v)| {
                    let mut s = dummy_step(
                        i,
                        Some(i as u64),
                        ControllerStatus::Tracking,
                        ObservationStatus::Valid,
                        [0.1, 0.3],
                        [0.1, 0.5],
                    );
                    s.sim_time_s = 0.01 * i as f64;
                    s.stereo.stereo_pitch_check = v;
                    s
                })
                .collect();
            summarize_run(&steps, 1.0, &AcceptanceGate::NONE).stereo
        };
        let gap = |n: usize| {
            let mut v = vec![Some(InOrder)];
            v.extend(vec![Some(NotChecked); n]);
            v.push(Some(InOrder));
            v
        };
        assert_eq!(run(gap(49)).stereo_pitch_check, Some(InOrder));
        assert_eq!(run(gap(50)).stereo_pitch_check, Some(NotChecked));
        assert!((run(gap(50)).stereo_pitch_unchecked_s.unwrap() - 0.51).abs() < 1e-9);
        let late = [vec![Some(NotChecked); 60], vec![Some(InOrder)]].concat();
        assert_eq!(run(late).stereo_pitch_check, Some(NotChecked));
        let never = run(vec![Some(NotChecked); 10]);
        assert_eq!(never.stereo_pitch_check, Some(NotChecked));
        assert_eq!(never.stereo_pitch_checked_frac, Some(0.0));
        assert_eq!(run(vec![None; 10]), StereoSummaryExt::default());
        // Pairs above the limit that never latched a fault: neither in order nor a fault.
        for (verdicts, above) in [
            (vec![Fault, Fault], 2),
            (vec![Fault, InOrder, InOrder, Fault, Fault], 3),
        ] {
            let ended_early = run(verdicts.into_iter().map(Some).collect());
            assert_eq!(ended_early.stereo_pitch_check, Some(NotChecked));
            assert_eq!(ended_early.stereo_pitch_pairs_above, Some(above));
        }
        assert_eq!(run(gap(1)).stereo_pitch_pairs_above, None);
    }

    #[test]
    fn a_stop_without_a_calibration_fault_does_not_pass_as_one() {
        let run = |fault: bool| {
            let mut step = dummy_step(
                0,
                Some(0),
                ControllerStatus::Stopped,
                ObservationStatus::Lost,
                [0.1, 0.3],
                [0.1, 0.5],
            );
            step.recovery_event = fault.then(|| vg_core::RecoveryEvent {
                kind: vg_core::RecoveryEventKind::CrossSensorCalibrationFault,
                detail: "test".to_owned(),
            });
            let gate = AcceptanceGate {
                expect_stopped: Some(StopCause::ObservationLost),
                expect_calibration_fault: true,
                ..AcceptanceGate::NONE
            };
            summarize_run(&[step], 1.0, &gate).success
        };
        assert!(run(true));
        assert!(!run(false));
    }
}
