//! How much memory a run can need, known before it starts.

use anyhow::Result;
use vg_core::{FidelityTier, StereoRigMode};
use vg_sim::{Cell, RayCache};

use crate::runner::{RunnerKind, runner_kind};
use crate::scenarios::ScenarioConfig;
use crate::sim_loop::step_count;

/// Upper bound of the parts of a run that grow with its cameras and its length (bytes).
///
/// It leaves out the table texture, the working memory of the renderer and the trackers, and the
/// log. Measured in release builds on a Mac, the peak was 0.1 GB above this bound with a wrist
/// camera of 3200 x 2400 pixels, and 0.3 GB above it for a run of 30,000 steps.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RunMemory {
    /// Pixel rays of every camera of the cell, as the run and later views of it hold them.
    pub rays: u64,
    /// Camera images that a caller keeps through a frame sink.
    pub images: u64,
}

impl RunMemory {
    /// Both parts together.
    #[must_use]
    pub const fn total(&self) -> u64 {
        self.rays.saturating_add(self.images)
    }
}

/// What a run of `cfg` in `cell` can need at most. It allocates nothing of that size.
///
/// # Errors
/// The simulator cannot run `cell`.
pub fn run_memory(cell: &Cell, cfg: &ScenarioConfig) -> Result<RunMemory> {
    let set = cell.assumed_calibration()?;
    let follow = cfg.object_follow.as_ref();
    let static_camera = follow.and_then(|f| f.static_camera.as_ref());

    let scale = follow.map_or(1.0, |f| f.eih_scale);
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let scaled = |n: u32| (f64::from(n) * scale).ceil() as u32;
    let wrist = set.eye_in_hand.resolution.map(scaled);
    let external = static_camera.map_or(set.external.resolution, |c| c.resolution);
    let pair = |rig: Option<&vg_core::StereoRigCalibration>| {
        rig.map_or([[0, 0]; 2], |r| [r.left.resolution, r.right.resolution])
    };
    let (wrist_pair, external_pair) =
        (pair(set.stereo_eih.as_ref()), pair(set.stereo_ext.as_ref()));

    let samples = follow.map(|_| vg_sim::MeshRenderConfig::default().supersample.into());
    let rays = [wrist, external]
        .into_iter()
        .chain(wrist_pair)
        .chain(external_pair)
        .map(|resolution| RayCache::max_heap_bytes(resolution, samples))
        .sum();

    let kind = runner_kind(cfg);
    let analytical = kind == RunnerKind::Analytical
        || kind == RunnerKind::PoseReach && cfg.fidelity != FidelityTier::SyntheticImage;
    let stereo = [StereoRigMode::WristStereo, StereoRigMode::DualStereo].contains(&cfg.stereo_rig);
    // A frame sink gets the images of the wrist, with a wrist pair those of its left camera.
    let kept = if analytical || static_camera.is_some() {
        [0, 0]
    } else if stereo && matches!(kind, RunnerKind::Image | RunnerKind::PoseReach) {
        wrist_pair[0]
    } else {
        wrist
    };
    let pixels = u64::from(kept[0]) * u64::from(kept[1]);
    Ok(RunMemory {
        rays,
        images: pixels.saturating_mul(captures(cfg)),
    })
}

/// Most images that the camera takes in a run: one at the start and one per period, at most one
/// per step.
fn captures(cfg: &ScenarioConfig) -> u64 {
    let steps = step_count(cfg);
    let last_s = (steps - 1) as f64 * cfg.dt_s;
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let periods = (last_s * cfg.timing.camera_fps.max(1.0) + 1e-6).floor() as u64;
    (steps as u64).min(periods + 1)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scenarios::ScenarioId;
    use crate::sim_loop::LoopKernel;

    /// The schedule of the loop kernel, whose sum of periods is not exact.
    #[test]
    fn no_schedule_takes_more_images_than_the_bound() {
        let mut cfg = ScenarioConfig::preset(ScenarioId::E4EyeInHandContourFollow);
        let cell = vg_sim::Workcell::nominal(Cell::built_in()).unwrap();
        for dt_s in [0.001, 0.01, 1.0 / 30.0, 0.1] {
            for duration_s in [0.2, 7.3, 30.0] {
                for fps in [0.5, 1.0, 29.97, 30.0, 60.0, 100.0, 200.0] {
                    (cfg.dt_s, cfg.duration_s, cfg.timing.camera_fps) = (dt_s, duration_s, fps);
                    let mut k = LoopKernel::new(
                        &cfg,
                        &cell,
                        crate::run_files::RunFiles::default(),
                        vg_core::DeterministicRng::new(1),
                        cell.home_q().to_vec(),
                        crate::wall_clock::WallClock::start(),
                    );
                    let mut taken = 0;
                    for step in 0..k.n_steps {
                        if k.camera_due(step as f64 * dt_s) {
                            k.next_capture_s += k.cam_period_s;
                            taken += 1;
                        }
                    }
                    let bound = captures(&cfg);
                    assert!(
                        taken <= bound,
                        "{dt_s} {duration_s} {fps}: {taken} > {bound}"
                    );
                    assert!(
                        bound <= taken + 1,
                        "{dt_s} {duration_s} {fps}: {taken} << {bound}"
                    );
                }
            }
        }
    }
}
