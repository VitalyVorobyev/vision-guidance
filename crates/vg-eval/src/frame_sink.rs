//! Passive observer hook exposing the exact eye-in-hand images fed to perception.
//!
//! A sink only receives a shared reference to an image the runner has already
//! rendered: it cannot influence RNG consumption, perception, control, or results.

use std::ops::ControlFlow;

use vg_core::{StepRecord, WorkpieceLibrary};
use vision_metrology::Image;

/// Passive observer of the eye-in-hand frames an image-based runner feeds to perception.
pub trait EihFrameSink {
    /// Called once per camera-capture step with the exact image handed to the tracker.
    fn on_eih_frame(&mut self, step_index: usize, sim_time_s: f64, image: &Image<u8>);
}

/// One eye-in-hand frame captured through an [`EihFrameSink`].
#[derive(Clone, Debug)]
pub struct CapturedEihFrame {
    /// Simulation step index at which the frame was captured.
    pub step_index: usize,
    /// Simulation time of the capture step (s).
    pub sim_time_s: f64,
    /// The exact 8-bit grayscale image processed by perception.
    pub image: Image<u8>,
}

impl EihFrameSink for Vec<CapturedEihFrame> {
    fn on_eih_frame(&mut self, step_index: usize, sim_time_s: f64, image: &Image<u8>) {
        self.push(CapturedEihFrame {
            step_index,
            sim_time_s,
            image: image.clone(),
        });
    }
}

/// Passive per-step observer of a run: the live-streaming hook.
///
/// Called by the shared loop kernel once per completed step, after its [`StepRecord`] is
/// assembled and after the step's wall time was measured, so whatever the sink does (encode an
/// image, sleep to pace a stream, send over a socket) is not counted in `wall_step_ms`, the
/// per-stage times or the run's `total_wall_time_ms`. It only receives shared references and
/// cannot influence the simulation. Returning [`ControlFlow::Break`] cancels the run: the
/// runner then returns an error that downcasts to [`RunCancelled`].
pub trait StepSink {
    /// `image` is the tracker-input image of this step when the step captured one (image
    /// based runners), `None` otherwise.
    fn on_step(&mut self, step: &StepRecord, image: Option<&Image<u8>>) -> ControlFlow<()>;
}

/// The error of a run stopped by its [`StepSink`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RunCancelled;

impl std::fmt::Display for RunCancelled {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("run cancelled by its step sink")
    }
}

impl std::error::Error for RunCancelled {}

/// Optional knobs and environment of a run.
///
/// `run_scenario` and `run_pose_reach` use the defaults; their `_with` variants take one of
/// these. The defaults (no sink, built-in workpieces only) reproduce every committed result.
#[derive(Default)]
pub struct RunOptions<'a> {
    /// Passive sink for every eye-in-hand (or laser-stripe) image fed to perception. Never
    /// influences the run; analytical scenarios render no images and never call it.
    pub frame_sink: Option<&'a mut dyn EihFrameSink>,
    /// Where object-follow (G7) runs resolve their workpiece. `None` = the built-in assets
    /// only; a local slug then fails with a configuration error.
    pub workpieces: Option<&'a WorkpieceLibrary>,
    /// Per-step observer that may cancel the run (live streaming). `None` leaves behaviour
    /// and output exactly as without it.
    pub step_sink: Option<&'a mut dyn StepSink>,
}

impl<'a> RunOptions<'a> {
    /// Options with `sink` as the frame sink.
    #[must_use]
    pub fn with_frame_sink(sink: &'a mut dyn EihFrameSink) -> Self {
        Self {
            frame_sink: Some(sink),
            workpieces: None,
            step_sink: None,
        }
    }

    /// Options with `sink` as the per-step observer.
    #[must_use]
    pub fn with_step_sink(sink: &'a mut dyn StepSink) -> Self {
        Self {
            step_sink: Some(sink),
            ..Self::default()
        }
    }

    /// These options also reporting every step to `sink`.
    #[must_use]
    pub fn and_step_sink(mut self, sink: &'a mut dyn StepSink) -> Self {
        self.step_sink = Some(sink);
        self
    }

    /// These options resolving workpieces through `library`.
    #[must_use]
    pub const fn with_workpieces(mut self, library: &'a WorkpieceLibrary) -> Self {
        self.workpieces = Some(library);
        self
    }
}
