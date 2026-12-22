//! The pass/fail gates of an object-follow report.

use super::{ObjectFollowGates, ObjectFollowReport};
use crate::metrics::exceeds;

pub(super) fn gate_failures(r: &ObjectFollowReport, g: &ObjectFollowGates) -> Vec<String> {
    let mut out = Vec::new();
    let mut check = |cond: bool, msg: String| {
        if cond {
            out.push(msg);
        }
    };
    let have_steady = r.follow.n > 0;
    if r.lock_time_s.is_none() {
        check(true, "object never acquired".to_owned());
    }
    if let Some(m) = g.max_lock_time_s {
        check(
            r.lock_time_s.is_none_or(|t| t > m),
            format!("lock-on {:?} s > {m} s", r.lock_time_s),
        );
    }
    if have_steady {
        if let Some(m) = g.max_follow_rms_mm {
            check(
                exceeds(r.follow.rms_mm, m),
                format!("follow RMS {:.2} mm > {m} mm", r.follow.rms_mm),
            );
        }
        if let Some(m) = g.max_follow_rms_deg {
            check(
                exceeds(r.follow.rms_deg, m),
                format!("follow RMS {:.2}° > {m}°", r.follow.rms_deg),
            );
        }
        if let Some(m) = g.max_follow_p95_mm {
            check(
                exceeds(r.follow.p95_mm, m),
                format!("follow p95 {:.2} mm > {m} mm", r.follow.p95_mm),
            );
        }
        if let Some(m) = g.max_follow_p95_deg {
            check(
                exceeds(r.follow.p95_deg, m),
                format!("follow p95 {:.2}° > {m}°", r.follow.p95_deg),
            );
        }
        if let Some(m) = g.max_est_rms_mm {
            check(
                exceeds(r.estimate.rms_mm, m),
                format!("estimate RMS {:.2} mm > {m} mm", r.estimate.rms_mm),
            );
        }
        if let Some(m) = g.max_est_rms_deg {
            check(
                exceeds(r.estimate.rms_deg, m),
                format!("estimate RMS {:.2}° > {m}°", r.estimate.rms_deg),
            );
        }
        if let (Some(m), Some(c)) = (g.min_coverage_95_pct, r.coverage_95_pct) {
            check(c < m, format!("covariance coverage {c:.1} % < {m} %"));
        }
    } else if r.lock_time_s.is_some() {
        check(true, "no steady-state window after lock-on".to_owned());
    }
    if let Some(m) = g.max_lost_frame_frac {
        let frac = r.frames.lost_after_lock as f64 / r.frames.after_lock.max(1) as f64;
        check(
            frac > m,
            format!("lost frames {:.1} % > {:.1} %", frac * 100.0, m * 100.0),
        );
    }
    if let Some(m) = g.max_symmetry_flips {
        check(
            r.symmetry_flips > m,
            format!("{} symmetry flips > {m}", r.symmetry_flips),
        );
    }
    if let Some(m) = g.max_reacquire_s {
        check(
            r.reacquire_s.is_none_or(|t| t > m),
            format!("re-acquisition {:?} s > {m} s", r.reacquire_s),
        );
    }
    if g.forbid_stop {
        check(r.stopped, "controller stopped".to_owned());
    }
    if let Some(m) = g.max_fov_exit_steps {
        check(
            r.fov_exit_steps > m,
            format!("object left the view for {} steps", r.fov_exit_steps),
        );
    }
    out
}
