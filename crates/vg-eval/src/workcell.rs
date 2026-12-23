//! The simulated cell that a scenario runs in.

use anyhow::Result;
use vg_sim::{Cell, CellDeviations, Workcell};

use crate::scenarios::ScenarioConfig;

/// `cell` as the runners simulate it for `cfg`: with the scenario's calibration errors and, for
/// object following, its static camera and the resolution of its wrist camera. Whoever draws or
/// renders a run again must use this workcell, too.
///
/// # Errors
/// The simulator cannot run the cell, or the scenario does not fit it: an error of a sensor the
/// cell does not have, a camera or a scale that is not valid.
pub fn scenario_workcell(cell: &Cell, cfg: &ScenarioConfig) -> Result<Workcell> {
    let follow = cfg.object_follow.as_ref();
    let static_camera = follow.and_then(|f| f.static_camera.as_ref());
    let mut deviations = CellDeviations {
        cameras: cfg.calibration_mismatch,
        laser: cfg.laser_mismatch,
        stereo: cfg.stereo_mismatch,
    };
    let with_camera;
    let mut cell = cell;
    if let Some(camera) = static_camera {
        deviations.cameras = camera.calibration_mismatch(&cfg.calibration_mismatch);
        with_camera = cell.with_external_camera(&camera.external_override())?;
        cell = &with_camera;
    }
    let workcell = if deviations.laser.force_grazing_incidence {
        Workcell::with_known_laser_mounting(cell, &deviations)?
    } else {
        Workcell::from_cell(cell, &deviations)?
    };
    let scale = follow.map_or(1.0, |f| f.eih_scale);
    Ok(workcell.with_eye_in_hand_scale(scale)?)
}
