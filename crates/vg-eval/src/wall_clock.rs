//! Wall-clock stopwatch for the `wall_step_ms` / `total_wall_time_ms` log fields.
//!
//! `std::time::Instant::now()` panics on `wasm32-unknown-unknown` (no clock without a host
//! import). Runners that must also work in the browser (`pose_reach`) take wall time through
//! this type: native targets measure with `Instant` exactly as before; on
//! `wasm32-unknown-unknown` the elapsed time is reported as `0.0`. Wall time never enters
//! the simulation, so simulated results are unaffected either way (invariant 7).

/// Started stopwatch.
#[derive(Clone, Copy, Debug)]
pub(crate) struct WallClock {
    #[cfg(not(all(target_arch = "wasm32", target_os = "unknown")))]
    start: std::time::Instant,
}

impl WallClock {
    /// `true` where [`Self::elapsed_ms`] measures real time (`false` on `wasm32-unknown-unknown`).
    pub(crate) const MEASURES: bool = !cfg!(all(target_arch = "wasm32", target_os = "unknown"));

    /// Start measuring.
    pub(crate) fn start() -> Self {
        Self {
            #[cfg(not(all(target_arch = "wasm32", target_os = "unknown")))]
            start: std::time::Instant::now(),
        }
    }

    /// Milliseconds since [`Self::start`] (`0.0` on `wasm32-unknown-unknown`).
    pub(crate) fn elapsed_ms(self) -> f64 {
        #[cfg(not(all(target_arch = "wasm32", target_os = "unknown")))]
        {
            self.start.elapsed().as_secs_f64() * 1000.0
        }
        #[cfg(all(target_arch = "wasm32", target_os = "unknown"))]
        {
            0.0
        }
    }
}
