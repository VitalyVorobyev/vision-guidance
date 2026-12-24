//! The pass/fail gates of an object-follow report.

use super::{ObjectFollowGates, ObjectFollowReport};
use crate::metrics::exceeds;

/// Failures of the report. A limit on a value that was not measured fails.
pub(crate) fn gate_failures(r: &ObjectFollowReport, g: &ObjectFollowGates) -> Vec<String> {
    let mut out = Vec::new();
    if r.lock_time_s.is_none() {
        out.push("object never acquired".to_owned());
    } else if r.follow.is_none() {
        out.push("no steady-state window after lock-on".to_owned());
    }
    let f = &r.frames;
    let lost = (f.after_lock > 0).then_some(f.lost_after_lock as f64 / f.after_lock as f64);
    let count = |n: Option<usize>| n.map(|n| n as f64);
    for (name, unit, digits, value, max) in [
        ("lock-on", " s", 2, r.lock_time_s, g.max_lock_time_s),
        (
            "follow RMS",
            " mm",
            2,
            r.follow.map(|e| e.rms_mm),
            g.max_follow_rms_mm,
        ),
        (
            "follow RMS",
            "°",
            2,
            r.follow.map(|e| e.rms_deg),
            g.max_follow_rms_deg,
        ),
        (
            "follow p95",
            " mm",
            2,
            r.follow.map(|e| e.p95_mm),
            g.max_follow_p95_mm,
        ),
        (
            "follow p95",
            "°",
            2,
            r.follow.map(|e| e.p95_deg),
            g.max_follow_p95_deg,
        ),
        (
            "estimate RMS",
            " mm",
            2,
            r.estimate.map(|e| e.rms_mm),
            g.max_est_rms_mm,
        ),
        (
            "estimate RMS",
            "°",
            2,
            r.estimate.map(|e| e.rms_deg),
            g.max_est_rms_deg,
        ),
        (
            "symmetry flips",
            "",
            0,
            count(r.symmetry_flips),
            count(g.max_symmetry_flips),
        ),
        ("re-acquisition", " s", 2, r.reacquire_s, g.max_reacquire_s),
        (
            "view exits",
            " steps",
            0,
            count(r.fov_exit_steps),
            count(g.max_fov_exit_steps),
        ),
    ] {
        match (value, max) {
            (_, None) => {}
            (Some(v), Some(max)) if !exceeds(v, max) => {}
            (Some(v), Some(max)) => out.push(format!("{name} {v:.digits$}{unit} > {max}{unit}")),
            (None, Some(max)) => out.push(format!("{name} not measured, gate {max}{unit}")),
        }
    }
    // Compared as a fraction: a rounded percentage would move the limit.
    if let Some(max) = g.max_lost_frame_frac {
        let max_pct = max * 100.0;
        match lost {
            Some(v) if !exceeds(v, max) => {}
            Some(v) => out.push(format!("lost frames {:.2} % > {max_pct:.2} %", v * 100.0)),
            None => out.push(format!("lost frames not measured, gate {max_pct:.2} %")),
        }
    }
    if let Some(min) = g.min_coverage_95_pct {
        match r.coverage_95_pct {
            Some(c) if c >= min => {}
            Some(c) => out.push(format!("covariance coverage {c:.1} % < {min} %")),
            None => out.push(format!("covariance coverage not measured, gate {min} %")),
        }
    }
    if g.forbid_stop && r.stopped {
        out.push("controller stopped".to_owned());
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::object_follow::run_object_follow;
    use crate::scenarios::{ScenarioConfig, ScenarioId};

    /// A report of a short run with every limit far away, so that only what a test changes fails.
    fn passing() -> (ObjectFollowReport, ObjectFollowGates) {
        let mut cfg = ScenarioConfig::preset(ScenarioId::G7DomeConveyorWobble);
        cfg.duration_s = 0.4;
        let spec = cfg.object_follow.as_mut().unwrap();
        spec.steady_after_lock_s = 0.1;
        let gates = ObjectFollowGates {
            max_est_rms_mm: Some(100.0),
            max_est_rms_deg: Some(100.0),
            min_coverage_95_pct: Some(1.0),
            max_follow_rms_mm: Some(1000.0),
            max_follow_rms_deg: Some(180.0),
            max_follow_p95_mm: Some(1000.0),
            max_follow_p95_deg: Some(180.0),
            ..spec.gates
        };
        let report = run_object_follow(&cfg).unwrap().report;
        assert_eq!(gate_failures(&report, &gates), Vec::<String>::new());
        (report, gates)
    }

    #[test]
    fn a_gate_on_a_value_that_was_not_measured_fails() {
        let (report, gates) = passing();
        let failures = |change: fn(&mut ObjectFollowReport)| {
            let mut r = report.clone();
            change(&mut r);
            gate_failures(&r, &gates).join("; ")
        };
        assert!(failures(|r| r.coverage_95_pct = None).contains("coverage"));
        assert!(failures(|r| r.coverage_95_pct = Some(f64::NAN)).contains("coverage"));
    }

    /// 1.27 % of the frames are lost. The limit is taken as it is written, not rounded.
    #[test]
    fn the_limit_on_lost_frames_is_exact() {
        let (mut report, mut gates) = passing();
        report.frames.after_lock = 10_000;
        report.frames.lost_after_lock = 127;
        for (max, fails) in [(0.0125, true), (0.0127, false), (0.013, false)] {
            gates.max_lost_frame_frac = Some(max);
            let failures = gate_failures(&report, &gates);
            assert_eq!(!failures.is_empty(), fails, "{max}: {failures:?}");
        }
    }

    /// A run that never finds its part has no follow error, no estimate and no frame after
    /// lock-on. Its report leaves them out and each limit on them names what is missing.
    #[test]
    fn a_run_without_a_lock_reports_no_error() {
        let mut cfg = ScenarioConfig::preset(ScenarioId::G7ClutterClassical);
        cfg.duration_s = 0.1;
        cfg.object_follow.as_mut().unwrap().gates = ObjectFollowGates {
            max_est_rms_mm: Some(100.0),
            max_lost_frame_frac: Some(1.0),
            max_symmetry_flips: Some(100),
            max_fov_exit_steps: Some(100),
            max_lock_time_s: None,
            ..passing().1
        };
        let report = run_object_follow(&cfg).unwrap().report;
        assert_eq!(report.lock_time_s, None);
        let json = serde_json::to_value(&report).unwrap();
        for key in [
            "follow",
            "follow_camera",
            "estimate",
            "symmetry_flips",
            "fov_exit_steps",
            "max_coast_s",
        ] {
            assert!(json.get(key).is_none(), "{key}: {}", json[key]);
        }
        let failures = report.failure_reasons;
        assert_eq!(failures[0], "object never acquired");
        for name in [
            "follow RMS",
            "follow p95",
            "estimate RMS",
            "covariance coverage",
            "lost frames",
            "symmetry flips",
            "view exits",
        ] {
            assert!(
                failures
                    .iter()
                    .any(|f| f.starts_with(name) && f.contains("not measured")),
                "{name}: {failures:?}"
            );
        }
    }
}
