//! Epipolar self-check watchdog over a rolling median of the per-frame epipolar residual.

use std::collections::VecDeque;

use serde::{Deserialize, Serialize};

use crate::util::median_finite;

/// Configuration for the rolling stereo epipolar calibration watchdog.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct StereoWatchdogConfig {
    /// Sliding frame history length used for the rolling median epipolar error.
    pub window_size: usize,
    /// Minimum frames required before triggering a calibration fault.
    pub min_frames: usize,
    /// Epipolar residual threshold above which frames count toward a fault (pixels).
    pub epipolar_threshold_px: f64,
    /// Consecutive frames exceeding the rolling threshold before latching `faulted = true`.
    pub consecutive_exceed_limit: usize,
}

impl Default for StereoWatchdogConfig {
    fn default() -> Self {
        Self {
            window_size: 15,
            min_frames: 5,
            epipolar_threshold_px: 0.60,
            consecutive_exceed_limit: 3,
        }
    }
}

/// Rolling epipolar residual monitor that flags unmodeled stereo roll/pitch/vergence drift.
#[derive(Clone, Debug)]
pub struct StereoCalibrationWatchdog {
    cfg: StereoWatchdogConfig,
    history: VecDeque<f64>,
    consecutive_exceed: usize,
    faulted: bool,
}

impl StereoCalibrationWatchdog {
    /// Create a fresh epipolar watchdog with `cfg`.
    #[must_use]
    pub fn new(cfg: StereoWatchdogConfig) -> Self {
        Self {
            cfg,
            history: VecDeque::with_capacity(cfg.window_size.max(1)),
            consecutive_exceed: 0,
            faulted: false,
        }
    }

    /// Record the frame's median epipolar residual (px) and return whether the watchdog is faulted.
    pub fn update(&mut self, median_epipolar_err_px: f64) -> bool {
        if !median_epipolar_err_px.is_finite() {
            return self.faulted;
        }
        let max_len = self.cfg.window_size.max(1);
        if self.history.len() >= max_len {
            self.history.pop_front();
        }
        self.history.push_back(median_epipolar_err_px);
        if self.history.len() >= self.cfg.min_frames
            && let Some(med) = self.rolling_median_px()
        {
            if med > self.cfg.epipolar_threshold_px {
                self.consecutive_exceed += 1;
                if self.consecutive_exceed >= self.cfg.consecutive_exceed_limit.max(1) {
                    self.faulted = true;
                }
            } else {
                self.consecutive_exceed = 0;
            }
        }
        self.faulted
    }

    /// Rolling median epipolar error over the active frame window (pixels).
    #[must_use]
    pub fn rolling_median_px(&self) -> Option<f64> {
        median_finite(self.history.iter().copied())
    }

    /// Whether the watchdog has latched a calibration fault.
    #[must_use]
    pub const fn is_faulted(&self) -> bool {
        self.faulted
    }

    /// Clear fault latch and sliding history.
    pub fn reset(&mut self) {
        self.history.clear();
        self.consecutive_exceed = 0;
        self.faulted = false;
    }
}
