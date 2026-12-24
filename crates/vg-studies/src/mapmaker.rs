//! MEANDER MapMaker Geometric Supervisory Assistant (`LIT-003`).
//!
//! Converts calibrated, strictly **observable/assumed** telemetry in an [`ExperimentLog`]
//! (`assumed_world_se3_cam`, `ObservationSummary`, `ControllerStatus`, `manipulability`,
//! `min_joint_margin_rad`, `actuator_saturated`, `cross_sensor_residual_px`) into a structured
//! geometric text map, quantitative telemetry digest, actionable findings, and config patch
//! suggestions for Studio / optional supervisory VLM reasoning.
//!
//! **Invariant (`AGENTS.md` #1 — No Truth Leakage):** This module never reads
//! `true_world_se3_*`, `TaskError`, `nees`, `perception_*_err`, or ground-truth `RunSummary`
//! fields, verified by `mapmaker_uses_zero_ground_truth_fields`.

use serde::{Deserialize, Serialize};
use vg_core::{ControllerStatus, ExperimentLog, FidelityTier, ObservationStatus};

/// Schema identifier for serialized [`MapMakerReport`] payloads.
pub const MAPMAKER_SCHEMA: &str = "vg-mapmaker/1";

/// Diagnostic severity attached to a [`MapMakerFinding`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MapMakerSeverity {
    Info,
    Warning,
    Critical,
}

/// Actionable diagnostic finding extracted purely from observable cell telemetry.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MapMakerFinding {
    pub code: String,
    pub severity: MapMakerSeverity,
    pub title: String,
    pub evidence: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub step_range: Option<[usize; 2]>,
}

/// Supervisory configuration recommendation emitted for operator or VLM inspection.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SupervisorAction {
    pub id: String,
    pub label: String,
    pub rationale: String,
    pub config_patch: serde_json::Value,
}

/// Strictly observable summary statistics (`zero ground truth`).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MapMakerTelemetryDigest {
    /// Absent, like the other values of the observations, in a run whose controller uses none.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub usable_obs_pct: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lost_or_clipped_pct: Option<f64>,
    /// Quality and age count the steps with a camera frame, and are absent without one.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mean_quality: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_quality: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub peak_age_ms: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mean_age_ms: Option<f64>,
    pub max_sigma_lat_mm: Option<f64>,
    pub min_manipulability: f64,
    pub saturation_pct: f64,
    pub hold_or_stop_pct: f64,
    pub max_epipolar_residual_px: Option<f64>,
    pub recovery_events: usize,
    pub assumed_cam_path_span_mm: [f64; 3],
}

/// Complete MEANDER `MapMaker` supervisory output for one [`ExperimentLog`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MapMakerReport {
    pub schema: String,
    pub scenario: String,
    pub fidelity: FidelityTier,
    pub steps: usize,
    pub sim_duration_s: f64,
    pub telemetry_digest: MapMakerTelemetryDigest,
    pub text_map: String,
    pub findings: Vec<MapMakerFinding>,
    pub recommended_actions: Vec<SupervisorAction>,
}

fn contiguous_step_range<F: Fn(&vg_core::StepRecord) -> bool>(
    steps: &[vg_core::StepRecord],
    pred: F,
) -> Option<[usize; 2]> {
    let first = steps.iter().position(&pred)?;
    let last = steps.iter().rposition(&pred)?;
    Some([steps[first].step, steps[last].step])
}

/// A measured value with its unit, or "none".
fn shown(value: Option<f64>, digits: usize, unit: &str) -> String {
    value.map_or_else(|| "none".to_owned(), |v| format!("{v:.digits$}{unit}"))
}

/// Build a geometric [`MapMakerReport`] strictly from observable/assumed run telemetry.
#[must_use]
pub fn build_mapmaker_report(log: &ExperimentLog) -> MapMakerReport {
    let n = log.steps.len();
    let sim_duration_s = log.steps.last().map_or(0.0, |s| s.sim_time_s);
    if n == 0 {
        return MapMakerReport {
            schema: MAPMAKER_SCHEMA.to_owned(),
            scenario: log.scenario_id.clone(),
            fidelity: log.fidelity,
            steps: 0,
            sim_duration_s: 0.0,
            telemetry_digest: MapMakerTelemetryDigest {
                usable_obs_pct: None,
                lost_or_clipped_pct: None,
                mean_quality: None,
                min_quality: None,
                peak_age_ms: None,
                mean_age_ms: None,
                max_sigma_lat_mm: None,
                min_manipulability: 0.0,
                saturation_pct: 0.0,
                hold_or_stop_pct: 0.0,
                max_epipolar_residual_px: None,
                recovery_events: 0,
                assumed_cam_path_span_mm: [0.0; 3],
            },
            text_map: format!(
                "MAPMAKER EMPTY RUN scenario={} fidelity={:?}",
                log.scenario_id, log.fidelity
            ),
            findings: vec![MapMakerFinding {
                code: "empty_run".to_owned(),
                severity: MapMakerSeverity::Warning,
                title: "Empty Run Log".to_owned(),
                evidence: "No telemetry steps recorded.".to_owned(),
                step_range: None,
            }],
            recommended_actions: Vec::new(),
        };
    }

    let nf = n as f64;
    let mut usable_cnt = 0usize;
    let mut lost_cnt = 0usize;
    let mut sat_cnt = 0usize;
    let mut hold_stop_cnt = 0usize;
    let mut stopped_cnt = 0usize;
    let mut recovery_cnt = 0usize;
    let mut max_sigma_lat: Option<f64> = None;
    let mut min_manip = f64::INFINITY;
    let mut max_epi_res: Option<f64> = None;

    let mut min_cam = [f64::INFINITY; 3];
    let mut max_cam = [f64::NEG_INFINITY; 3];
    let mut has_cam = false;

    for st in &log.steps {
        if st.observation.status.is_usable() {
            usable_cnt += 1;
        }
        if matches!(
            st.observation.status,
            ObservationStatus::Lost | ObservationStatus::OutOfView
        ) {
            lost_cnt += 1;
        }
        if let Some(sl) = st.observation.sigma_lat_mm {
            max_sigma_lat = Some(max_sigma_lat.map_or(sl, |cur| cur.max(sl)));
        }
        if st.actuator_saturated {
            sat_cnt += 1;
        }
        if matches!(
            st.command.status,
            ControllerStatus::Hold | ControllerStatus::Stopped | ControllerStatus::SingularityGuard
        ) {
            hold_stop_cnt += 1;
        }
        if st.command.status == ControllerStatus::Stopped {
            stopped_cnt += 1;
        }
        if st.recovery_event.is_some() {
            recovery_cnt += 1;
        }
        min_manip = min_manip.min(st.manipulability);
        if let Some(r_px) = st.laser.cross_sensor_residual_px {
            max_epi_res = Some(max_epi_res.map_or(r_px, |cur| cur.max(r_px)));
        }
        if let Some(cam) = st
            .assumed_world_se3_cam
            .as_ref()
            .or(st.assumed_world_se3_tcp.as_ref())
        {
            has_cam = true;
            let p = cam.translation.vector;
            for i in 0..3 {
                min_cam[i] = min_cam[i].min(p[i] * 1000.0);
                max_cam[i] = max_cam[i].max(p[i] * 1000.0);
            }
        }
    }

    let span_mm = if has_cam {
        [
            (max_cam[0] - min_cam[0]).max(0.0),
            (max_cam[1] - min_cam[1]).max(0.0),
            (max_cam[2] - min_cam[2]).max(0.0),
        ]
    } else {
        [0.0; 3]
    };

    let observed = log.summary.tracking_coverage_pct.is_some();
    // Before the first frame a step has no age and no quality.
    let with_frame = |get: fn(&vg_core::ObservationSummary) -> f64| -> Vec<f64> {
        let seen = log.steps.iter().map(|s| &s.observation);
        seen.filter(|o| observed && o.seq.is_some())
            .map(get)
            .collect()
    };
    let (qualities, ages) = (with_frame(|o| o.quality), with_frame(|o| o.age_ms));
    let mean = |v: &[f64]| (!v.is_empty()).then(|| v.iter().sum::<f64>() / v.len() as f64);

    let digest = MapMakerTelemetryDigest {
        usable_obs_pct: observed.then(|| 100.0 * usable_cnt as f64 / nf),
        lost_or_clipped_pct: observed.then(|| 100.0 * lost_cnt as f64 / nf),
        mean_quality: mean(&qualities),
        min_quality: qualities.iter().copied().reduce(f64::min),
        peak_age_ms: ages.iter().copied().reduce(f64::max),
        mean_age_ms: mean(&ages),
        max_sigma_lat_mm: max_sigma_lat,
        min_manipulability: if min_manip.is_finite() {
            min_manip
        } else {
            0.0
        },
        saturation_pct: 100.0 * sat_cnt as f64 / nf,
        hold_or_stop_pct: 100.0 * hold_stop_cnt as f64 / nf,
        max_epipolar_residual_px: max_epi_res,
        recovery_events: recovery_cnt,
        assumed_cam_path_span_mm: span_mm,
    };

    let mut findings = Vec::new();
    let mut actions = Vec::new();

    if digest.lost_or_clipped_pct.is_some_and(|pct| pct >= 5.0) || stopped_cnt > 0 {
        findings.push(MapMakerFinding {
            code: "tracking_loss_or_stop".to_owned(),
            severity: MapMakerSeverity::Critical,
            title: "FOV / Tracking Loss or Safe Stop".to_owned(),
            evidence: format!(
                "lost/out-of-view frames: {}, {:.1}% Hold/Stop/Guard steps ({stopped_cnt} Stopped).",
                shown(digest.lost_or_clipped_pct, 1, "%"),
                digest.hold_or_stop_pct
            ),
            step_range: contiguous_step_range(&log.steps, |s| {
                matches!(
                    s.observation.status,
                    ObservationStatus::Lost | ObservationStatus::OutOfView
                ) || s.command.status == ControllerStatus::Stopped
            }),
        });
        actions.push(SupervisorAction {
            id: "enable_fov_governor".to_owned(),
            label: "Enable FOV Reference Governor (LIT-010)".to_owned(),
            rationale: "Predictive backtracking keeps target features inside pixel safety margins on wide starts.".to_owned(),
            config_patch: serde_json::json!({"pose_reach": {"fov_governor": {"enabled": true}}}),
        });
    }

    if digest.min_quality.is_some_and(|q| q < 0.45) || max_sigma_lat.is_some_and(|s| s > 2.0) {
        findings.push(MapMakerFinding {
            code: "glare_or_low_quality".to_owned(),
            severity: MapMakerSeverity::Warning,
            title: "Degraded Edge Support / Specular Glare".to_owned(),
            evidence: format!(
                "min_quality={}, mean_quality={}, max_sigma_lat={}.",
                shown(digest.min_quality, 3, ""),
                shown(digest.mean_quality, 3, ""),
                shown(digest.max_sigma_lat_mm, 2, " mm")
            ),
            step_range: contiguous_step_range(&log.steps, |s| {
                s.observation.seq.is_some() && s.observation.quality < 0.45
            }),
        });
        actions.push(SupervisorAction {
            id: "switch_wrist_stereo_or_cross_pol".to_owned(),
            label: "Switch to Wrist Stereo / Cross-Polarized Lighting".to_owned(),
            rationale: "Reduces specular false edges via passive binocular diversity or crossed coaxial polarization.".to_owned(),
            config_patch: serde_json::json!({
                "stereo_rig": "wrist_stereo",
                "render": {"shading": "photometric", "photometric": {"polarization": "cross_polarized"}}
            }),
        });
    }

    if digest.peak_age_ms.is_some_and(|age| age >= 60.0) {
        findings.push(MapMakerFinding {
            code: "high_latency_staleness".to_owned(),
            severity: MapMakerSeverity::Warning,
            title: "High End-to-End Pipeline Latency".to_owned(),
            evidence: format!(
                "peak_age_ms={} (mean {}).",
                shown(digest.peak_age_ms, 1, " ms"),
                shown(digest.mean_age_ms, 1, " ms")
            ),
            step_range: contiguous_step_range(&log.steps, |s| s.observation.age_ms >= 60.0),
        });
        actions.push(SupervisorAction {
            id: "enable_delay_filter".to_owned(),
            label: "Enable Timestamp-Aware Delay Filter".to_owned(),
            rationale:
                "Forward-predicts edge/pose state across burst delays while tracking velocity."
                    .to_owned(),
            config_patch: serde_json::json!({"contour": {"use_delay_filter": true}}),
        });
    }

    if digest.saturation_pct >= 25.0 || digest.min_manipulability < 0.025 {
        findings.push(MapMakerFinding {
            code: "kinematic_stress".to_owned(),
            severity: MapMakerSeverity::Warning,
            title: "Actuator Saturation or Low Manipulability".to_owned(),
            evidence: format!(
                "saturation={:.1}%, min_manipulability={:.4}.",
                digest.saturation_pct, digest.min_manipulability
            ),
            step_range: contiguous_step_range(&log.steps, |s| {
                s.actuator_saturated || s.manipulability < 0.025
            }),
        });
        actions.push(SupervisorAction {
            id: "enable_bound_mpc".to_owned(),
            label: "Enable BoundMPC Corridor Governor (LIT-009)".to_owned(),
            rationale: "Modulates tangential feed speed inside curvature corridors to curb joint/corner stress.".to_owned(),
            config_patch: serde_json::json!({"contour": {"bound_mpc": {"enabled": true}}}),
        });
    }

    if let Some(epi) = digest.max_epipolar_residual_px
        && epi > 2.5
    {
        findings.push(MapMakerFinding {
            code: "epipolar_calibration_drift".to_owned(),
            severity: MapMakerSeverity::Critical,
            title: "Elevated Cross-Sensor Epipolar Residual".to_owned(),
            evidence: format!("max_epipolar_residual_px={epi:.2} px (> 2.5 px watchdog bound)."),
            step_range: contiguous_step_range(&log.steps, |s| {
                s.laser.cross_sensor_residual_px.is_some_and(|v| v > 2.5)
            }),
        });
    }

    if findings.is_empty() {
        findings.push(MapMakerFinding {
            code: "nominal_tracking".to_owned(),
            severity: MapMakerSeverity::Info,
            title: "Nominal Observable Cell Telemetry".to_owned(),
            evidence: format!(
                "usable_obs={}, mean_quality={}, peak_age={}, min_manip={:.4}.",
                shown(digest.usable_obs_pct, 1, "%"),
                shown(digest.mean_quality, 3, ""),
                shown(digest.peak_age_ms, 1, " ms"),
                digest.min_manipulability
            ),
            step_range: None,
        });
    }

    let text_map = format!(
        "MEANDER-MAPMAKER v1\n\
         scenario={scenario} fidelity={fid:?} steps={n} duration={dur:.2}s\n\
         assumed_cam_span_mm=[{sx:.1}, {sy:.1}, {sz:.1}]\n\
         obs: usable={usable} lost_or_clipped={lost} mean_q={mq} min_q={minq} peak_age={pa}\n\
         control: hold_stop_guard={hs:.1}% sat={sat:.1}% min_manip={mm:.4} max_epi_px={epi}\n\
         recoveries={rec} findings={fc} [{codes}]",
        scenario = log.scenario_id,
        fid = log.fidelity,
        dur = sim_duration_s,
        sx = span_mm[0],
        sy = span_mm[1],
        sz = span_mm[2],
        usable = shown(digest.usable_obs_pct, 1, "%"),
        lost = shown(digest.lost_or_clipped_pct, 1, "%"),
        mq = shown(digest.mean_quality, 3, ""),
        minq = shown(digest.min_quality, 3, ""),
        pa = shown(digest.peak_age_ms, 1, "ms"),
        hs = digest.hold_or_stop_pct,
        sat = digest.saturation_pct,
        mm = digest.min_manipulability,
        epi = shown(digest.max_epipolar_residual_px, 2, ""),
        rec = digest.recovery_events,
        fc = findings.len(),
        codes = findings
            .iter()
            .map(|f| f.code.as_str())
            .collect::<Vec<_>>()
            .join(",")
    );

    MapMakerReport {
        schema: MAPMAKER_SCHEMA.to_owned(),
        scenario: log.scenario_id.clone(),
        fidelity: log.fidelity,
        steps: n,
        sim_duration_s,
        telemetry_digest: digest,
        text_map,
        findings,
        recommended_actions: actions,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use vg_eval::run_scenario;
    use vg_eval::{ScenarioConfig, ScenarioId};

    /// Steps before the first camera frame have no age and no quality.
    #[test]
    fn steps_without_a_frame_do_not_count_for_age_and_quality() {
        let mut cfg = ScenarioConfig::preset(ScenarioId::E4SpecularGlare);
        cfg.duration_s = 0.5;
        let mut log = run_scenario(&cfg).unwrap();
        let frame = log.steps.last().unwrap().observation.clone();
        assert!(frame.seq.is_some() && frame.age_ms > 0.0);
        let n = log.steps.len();
        for (k, step) in log.steps.iter_mut().enumerate() {
            step.observation = frame.clone();
            if 2 * k < n {
                step.observation.seq = None;
                (step.observation.age_ms, step.observation.quality) = (0.0, 0.0);
            }
        }
        let digest = build_mapmaker_report(&log).telemetry_digest;
        assert!((digest.mean_age_ms.unwrap() - frame.age_ms).abs() < 1e-9);
        assert_eq!(digest.min_quality, Some(frame.quality));
        for step in &mut log.steps {
            step.observation.seq = None;
        }
        let report = build_mapmaker_report(&log);
        assert_eq!(report.telemetry_digest.mean_age_ms, None);
        assert_eq!(report.telemetry_digest.mean_quality, None);
        assert_eq!(report.telemetry_digest.usable_obs_pct, Some(100.0));

        let mut open_loop = ScenarioConfig::preset(ScenarioId::E4OpenLoopBaseline);
        open_loop.duration_s = 0.2;
        let digest = build_mapmaker_report(&run_scenario(&open_loop).unwrap()).telemetry_digest;
        assert_eq!(digest.usable_obs_pct, None, "an open-loop run uses none");
        assert_eq!(digest.mean_age_ms, None);
        assert!(
            report.text_map.contains("peak_age=none"),
            "{}",
            report.text_map
        );
    }

    #[test]
    fn mapmaker_uses_zero_ground_truth_fields() {
        let cfg = ScenarioConfig::preset(ScenarioId::E4SpecularGlare);
        let base_log = run_scenario(&cfg).unwrap();
        let rep_a = build_mapmaker_report(&base_log);
        assert_eq!(rep_a.schema, MAPMAKER_SCHEMA);
        assert!(!rep_a.findings.is_empty());

        let mut mutated = base_log;
        mutated.summary.cross_track_rms_mm = Some(9999.0);
        mutated.summary.yaw_rms_deg = Some(8888.0);
        mutated.summary.nees_mean = Some(7777.0);
        for st in &mut mutated.steps {
            st.true_world_se3_tcp.translation.vector.x += 42.0;
            st.true_world_se3_cam.translation.vector.y -= 17.0;
            st.true_world_se3_object.translation.vector.z += 9.0;
            st.error.cross_track_mm = Some(123.45);
            st.error.pose_pos_mm = Some(456.78);
            st.nees = Some(999.0);
            st.observation.perception_lat_err_mm = Some(55.0);
            st.observation.perception_yaw_err_deg = Some(33.0);
        }
        let rep_b = build_mapmaker_report(&mutated);
        assert_eq!(
            serde_json::to_string(&rep_a).unwrap(),
            serde_json::to_string(&rep_b).unwrap(),
            "MapMakerReport must be strictly invariant to all ground-truth fields"
        );
    }
}
