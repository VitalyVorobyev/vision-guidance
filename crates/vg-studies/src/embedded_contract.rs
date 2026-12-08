//! Log-to-log comparison contract intended for desktop-vs-embedded (i.MX95) parity checks.
//!
//! This module only compares two [`ExperimentLog`]s. No embedded device has produced a log
//! yet: the single test (`crates/vg-studies/tests/embedded_parity.rs`) compares a desktop log with a
//! perturbed copy of itself, which is a self-test of this comparison, not device parity.
//!
//! What is compared, per aligned step: observed lateral error, propagated lateral sigma,
//! the three **linear** components of the commanded TCP twist, `ObservationStatus` and
//! `ControllerStatus`. Angular twist components, joint commands and timing are **not**
//! compared (known gap, roadmap item E2 in `docs/ROADMAP.md`).

use serde::{Deserialize, Serialize};
use vg_core::ExperimentLog;

/// Numerical & discrete-state tolerances for comparing a reference log against a second
/// log of the same input frames (intended use: desktop reference vs embedded device).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct ParityTolerance {
    /// Maximum allowed difference in observed lateral edge error (mm).
    pub max_obs_lat_diff_mm: f64,
    /// Maximum allowed difference in propagated uncertainty `sigma_lat_mm` (mm).
    pub max_sigma_diff_mm: f64,
    /// Maximum allowed difference in commanded TCP linear twist component (m/s).
    pub max_twist_diff_mps: f64,
    /// Require identical `ObservationStatus` and `ControllerStatus` on every step.
    pub require_exact_status_match: bool,
}

impl Default for ParityTolerance {
    fn default() -> Self {
        Self {
            max_obs_lat_diff_mm: 0.05,
            max_sigma_diff_mm: 0.05,
            max_twist_diff_mps: 0.005,
            require_exact_status_match: true,
        }
    }
}

/// Result of [`compare_desktop_vs_device`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct EmbeddedParityReport {
    /// Number of aligned steps verified.
    pub steps_compared: usize,
    /// Maximum absolute difference in observed lateral edge offset (mm).
    pub max_obs_lat_diff_mm: f64,
    /// Maximum absolute difference in propagated 1-sigma uncertainty (mm).
    pub max_sigma_diff_mm: f64,
    /// Maximum absolute difference over the three linear TCP twist components (m/s).
    /// Angular components are not compared.
    pub max_twist_diff_mps: f64,
    /// Number of steps where `ObservationStatus` differed.
    pub status_mismatches: usize,
    /// Number of steps where `ControllerStatus` differed.
    pub mode_mismatches: usize,
    /// Overall pass verdict (`true` iff all tolerances & status matches hold).
    pub passed: bool,
    /// Human-readable violation reasons when `passed == false`.
    pub failure_reasons: Vec<String>,
}

/// Compare a reference [`ExperimentLog`] (`desktop`) against a second log (`device`) step by step.
///
/// The function has no notion of where either log came from. Twist comparison covers the
/// linear components `tcp_twist_base[0..3]` only.
#[must_use]
pub fn compare_desktop_vs_device(
    desktop: &ExperimentLog,
    device: &ExperimentLog,
    tol: &ParityTolerance,
) -> EmbeddedParityReport {
    let mut failure_reasons = Vec::new();
    if desktop.steps.len() != device.steps.len() {
        failure_reasons.push(format!(
            "step count mismatch: desktop={} vs device={}",
            desktop.steps.len(),
            device.steps.len()
        ));
    }

    let n = desktop.steps.len().min(device.steps.len());
    let mut max_obs_lat_diff_mm = 0.0_f64;
    let mut max_sigma_diff_mm = 0.0_f64;
    let mut max_twist_diff_mps = 0.0_f64;
    let mut status_mismatches = 0usize;
    let mut mode_mismatches = 0usize;

    for i in 0..n {
        let a = &desktop.steps[i];
        let b = &device.steps[i];
        if a.observation.status != b.observation.status {
            status_mismatches += 1;
        }
        if a.command.status != b.command.status {
            mode_mismatches += 1;
        }
        if let (Some(la), Some(lb)) = (
            a.observation.observed_lateral_mm,
            b.observation.observed_lateral_mm,
        ) {
            max_obs_lat_diff_mm = max_obs_lat_diff_mm.max((la - lb).abs());
        } else if a.observation.observed_lateral_mm.is_some()
            != b.observation.observed_lateral_mm.is_some()
        {
            status_mismatches += 1;
        }
        if let (Some(sa), Some(sb)) = (a.observation.sigma_lat_mm, b.observation.sigma_lat_mm) {
            max_sigma_diff_mm = max_sigma_diff_mm.max((sa - sb).abs());
        }
        for k in 0..3 {
            max_twist_diff_mps = max_twist_diff_mps
                .max((a.command.tcp_twist_base[k] - b.command.tcp_twist_base[k]).abs());
        }
    }

    if n == 0 {
        failure_reasons.push("no overlapping steps to compare".to_owned());
    }
    if max_obs_lat_diff_mm > tol.max_obs_lat_diff_mm {
        failure_reasons.push(format!(
            "max_obs_lat_diff_mm {max_obs_lat_diff_mm:.4} > {:.4}",
            tol.max_obs_lat_diff_mm
        ));
    }
    if max_sigma_diff_mm > tol.max_sigma_diff_mm {
        failure_reasons.push(format!(
            "max_sigma_diff_mm {max_sigma_diff_mm:.4} > {:.4}",
            tol.max_sigma_diff_mm
        ));
    }
    if max_twist_diff_mps > tol.max_twist_diff_mps {
        failure_reasons.push(format!(
            "max_twist_diff_mps {max_twist_diff_mps:.5} > {:.5}",
            tol.max_twist_diff_mps
        ));
    }
    if tol.require_exact_status_match && (status_mismatches > 0 || mode_mismatches > 0) {
        failure_reasons.push(format!(
            "discrete state mismatches: obs_status={status_mismatches}, ctrl_status={mode_mismatches}"
        ));
    }

    EmbeddedParityReport {
        steps_compared: n,
        max_obs_lat_diff_mm,
        max_sigma_diff_mm,
        max_twist_diff_mps,
        status_mismatches,
        mode_mismatches,
        passed: failure_reasons.is_empty(),
        failure_reasons,
    }
}
