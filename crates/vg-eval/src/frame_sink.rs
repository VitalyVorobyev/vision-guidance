//! Passive observer hook exposing the exact eye-in-hand images fed to perception.
//!
//! A sink only receives a shared reference to an image the runner has already
//! rendered: it cannot influence RNG consumption, perception, control, or results.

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

/// Optional knobs of a run that do not change its result.
///
/// `run_scenario` and `run_pose_reach` use the defaults; their `_with` variants take one of
/// these.
#[derive(Default)]
pub struct RunOptions<'a> {
    /// Passive sink for every eye-in-hand (or laser-stripe) image fed to perception. Never
    /// influences the run; analytical scenarios render no images and never call it.
    pub frame_sink: Option<&'a mut dyn EihFrameSink>,
}

impl<'a> RunOptions<'a> {
    /// Options with `sink` as the frame sink.
    #[must_use]
    pub fn with_frame_sink(sink: &'a mut dyn EihFrameSink) -> Self {
        Self {
            frame_sink: Some(sink),
        }
    }
}
